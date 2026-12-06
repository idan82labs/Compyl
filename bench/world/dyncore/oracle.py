"""MuJoCo oracle for forma-dyn (reference only; never a dependency of the engine).

Run from a scratch directory (MuJoCo may write MUJOCO_LOG.TXT into the working directory),
with the venv's interpreter in isolated mode:

    cd $SCRATCH && $VENV/bin/python -I $REPO/bench/world/dyncore/oracle.py <cmd> ...

Commands (all outputs are "DYNO1" files: one ASCII header line `name:count ...`, then the
fields as little-endian float64 in header order):

    model  XML OUT                     compiled model arrays + qpos0 kinematics (gate S0)
    states XML N SEED OUT              N random states: M, bias, passive, actuator force,
                                       unconstrained acceleration, inverse dynamics, an
                                       exact-arithmetic-refined M^-1 qfrc_smooth and MuJoCo's
                                       own forward(inverse(qacc)) round trip (gate S1)
    traj   XML SECONDS SEED OUT [INTEGRATOR [AMP]]
                                       contact-free trajectory with seeded piecewise-constant
                                       controls scaled by AMP (default 1); all constraints
                                       disabled; also MuJoCo against itself from a one-ulp
                                       qvel perturbation (gate S2)
    calib  XML TRAJ DQ DV OUT          MuJoCo against itself on the run in TRAJ with its
                                       initial state perturbed once by (DQ, DV) along 16 seeded
                                       directions: median divergence at 1 s (S2 calibrated gate)
    timing XML                         MuJoCo per-call times for the harness's timing table
    cprof  XML WHAT N                  one stage N times for an instruction-count profiler
    ctiming XML                        constrained mj_forward / mj_step (contact disabled, the
                                       model's equality constraints and limits active), with
                                       the pybind call overhead measured on mj_kinematics of a
                                       one-body model
    contacts XML SECONDS OUT [KEY [CONE]]
                                       S5 contact parity run: per-step state, qacc and contacts
                                       at MuJoCo's accuracy setting, plus a 1e-12 calibration run
    trajeq XML SECONDS SEED OUT [INTEGRATOR]
                                       as traj, but with equality constraints on (contact,
                                       limits, friction loss off); logs the equality residual
    geoms  XML OUT                     compiled geom, mesh, pair and exclude arrays; mesh files
                                       and scales from the spec into OUT.meshes (tab-separated)
    gear   OUT RATIO OMEGA REVS DT SOLREF0 SOLREF1 [INTEGRATOR [LOAD [DAMP]]]
                                       gear pair as a MuJoCo joint equality, driven by
                                       LOAD·(1 + sin(t)/2) against damping DAMP: phase log;
                                       the model is written to OUT.xml
"""
import sys
import time
from fractions import Fraction

import numpy as np
import mujoco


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


def read(path):
    with open(path, "rb") as f:
        data = f.read()
    nl = data.index(b"\n")
    head = data[:nl].decode().split()
    assert head[0] == "DYNO1"
    out, off = {}, nl + 1
    for item in head[1:]:
        name, n = item.rsplit(":", 1)
        n = int(n)
        out[name] = np.frombuffer(data[off:off + 8 * n], dtype="<f8").copy()
        off += 8 * n
    return out


def model_cmd(xml, out):
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # full inertia tensor about the COM in body axes, from the principal representation
    full = []
    for i in range(m.nbody):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, m.body_iquat[i])
        R = R.reshape(3, 3)
        full.append(R @ np.diag(m.body_inertia[i]) @ R.T)
    na = max(m.nu, 1)
    f = [
        ("sizes", [m.nq, m.nv, m.nu, m.na, m.nbody, m.njnt, m.neq, m.ntendon]),
        ("opt", [m.opt.timestep, *m.opt.gravity, m.opt.integrator]),
        # further options and disable flags (S0 extension after the independent verification)
        ("opt2", [m.opt.impratio, m.opt.cone, m.opt.tolerance, m.opt.iterations,
                  m.opt.ls_iterations, m.opt.ls_tolerance, m.opt.disableflags]),
        ("body_parentid", m.body_parentid),
        ("body_pos", m.body_pos),
        ("body_quat", m.body_quat),
        ("body_ipos", m.body_ipos),
        ("body_iquat", m.body_iquat),
        ("body_mass", m.body_mass),
        ("body_inertia", m.body_inertia),
        ("body_fullinertia", np.array(full)),
        ("body_subtreemass", m.body_subtreemass),
        ("jnt_type", m.jnt_type),
        ("jnt_bodyid", m.jnt_bodyid),
        ("jnt_qposadr", m.jnt_qposadr),
        ("jnt_dofadr", m.jnt_dofadr),
        ("jnt_pos", m.jnt_pos),
        ("jnt_axis", m.jnt_axis),
        ("jnt_range", m.jnt_range),
        ("jnt_limited", m.jnt_limited),
        ("jnt_stiffness", m.jnt_stiffness),
        ("jnt_actfrclimited", m.jnt_actfrclimited),
        ("jnt_actfrcrange", m.jnt_actfrcrange),
        ("jnt_margin", m.jnt_margin),
        ("jnt_solref", m.jnt_solref),
        ("jnt_solimp", m.jnt_solimp),
        ("qpos0", m.qpos0),
        ("qpos_spring", m.qpos_spring),
        ("dof_parentid", m.dof_parentid),
        ("dof_armature", m.dof_armature),
        ("dof_damping", m.dof_damping),
        ("dof_frictionloss", m.dof_frictionloss),
        ("act_trntype", m.actuator_trntype),
        ("act_trnid", m.actuator_trnid[:, 0] if m.nu else []),
        ("act_gear", m.actuator_gear[:, 0] if m.nu else []),
        ("act_dyntype", m.actuator_dyntype),
        ("act_gaintype", m.actuator_gaintype),
        ("act_biastype", m.actuator_biastype),
        ("act_dynprm", m.actuator_dynprm[:, :3] if m.nu else []),
        ("act_gainprm", m.actuator_gainprm[:, :3] if m.nu else []),
        ("act_biasprm", m.actuator_biasprm[:, :3] if m.nu else []),
        ("act_ctrlrange", m.actuator_ctrlrange),
        ("act_ctrllimited", m.actuator_ctrllimited),
        ("act_forcerange", m.actuator_forcerange),
        ("act_forcelimited", m.actuator_forcelimited),
        ("act_actrange", m.actuator_actrange),
        ("act_actlimited", m.actuator_actlimited),
        ("act_actearly", m.actuator_actearly),
        ("eq_type", m.eq_type),
        ("eq_obj1id", m.eq_obj1id),
        ("eq_obj2id", m.eq_obj2id),
        ("eq_data", m.eq_data[:, :11] if m.neq else []),
        ("eq_solref", m.eq_solref),
        ("eq_solimp", m.eq_solimp),
        ("eq_active0", m.eq_active0),
        ("eq_objtype", m.eq_objtype),
        ("site_bodyid", m.site_bodyid),
        ("site_pos", m.site_pos),
        # keyframes (MuJoCo normalises their quaternions at compile time)
        ("nkey", [m.nkey]),
        ("key_qpos", m.key_qpos),
        ("key_qvel", m.key_qvel),
        ("key_ctrl", m.key_ctrl),
        ("key_act", m.key_act),
        ("ten_lengthspring", m.tendon_lengthspring),
        ("ten_stiffness", m.tendon_stiffness),
        ("ten_damping", m.tendon_damping),
        # qpos0 kinematics
        ("xpos", d.xpos),
        ("xquat", d.xquat),
        ("xipos", d.xipos),
        ("subtree_com", d.subtree_com),
        ("xaxis", d.xaxis),
        ("xanchor", d.xanchor),
    ]
    write(out, f)


def geoms_cmd(xml, out):
    m = mujoco.MjModel.from_xml_path(xml)
    f = [
        ("sizes", [m.ngeom, m.nmesh, m.npair, m.nexclude, m.nbody]),
        ("geom_type", m.geom_type),
        ("geom_bodyid", m.geom_bodyid),
        ("geom_size", m.geom_size),
        ("geom_pos", m.geom_pos),
        ("geom_quat", m.geom_quat),
        ("geom_contype", m.geom_contype),
        ("geom_conaffinity", m.geom_conaffinity),
        ("geom_condim", m.geom_condim),
        ("geom_priority", m.geom_priority),
        ("geom_friction", m.geom_friction),
        ("geom_solref", m.geom_solref),
        ("geom_solimp", m.geom_solimp),
        ("geom_margin", m.geom_margin),
        ("geom_gap", m.geom_gap),
        ("geom_group", m.geom_group),
        ("geom_dataid", m.geom_dataid),
        ("body_geomadr", m.body_geomadr),
        ("body_geomnum", m.body_geomnum),
        ("mesh_pos", m.mesh_pos),
        ("mesh_quat", m.mesh_quat),
        ("mesh_scale", m.mesh_scale),
        ("pair_geom1", m.pair_geom1),
        ("pair_geom2", m.pair_geom2),
        ("pair_dim", m.pair_dim),
        ("pair_friction", m.pair_friction),
        ("pair_solref", m.pair_solref),
        ("pair_solreffriction", m.pair_solreffriction),
        ("pair_solimp", m.pair_solimp),
        ("pair_margin", m.pair_margin),
        ("pair_gap", m.pair_gap),
        ("exclude_signature", m.exclude_signature),
    ]
    write(out, f)
    spec = mujoco.MjSpec.from_file(xml)
    with open(out + ".meshes", "w") as fh:
        for i in range(m.nmesh):
            sm = spec.mesh(m.mesh(i).name)
            fh.write(f"{m.mesh(i).name}\t{sm.file}\t{spec.meshdir}\n")


def random_qpos(m, rng):
    q = m.qpos0.copy()
    for j in range(m.njnt):
        a = m.jnt_qposadr[j]
        t = m.jnt_type[j]
        if t == mujoco.mjtJoint.mjJNT_FREE:
            q[a:a + 3] = rng.normal(0, 1, 3)
            u = rng.normal(0, 1, 4)
            q[a + 3:a + 7] = u / np.linalg.norm(u)
        elif t == mujoco.mjtJoint.mjJNT_BALL:
            u = rng.normal(0, 1, 4)
            q[a:a + 4] = u / np.linalg.norm(u)
        else:
            if m.jnt_limited[j]:
                lo, hi = m.jnt_range[j]
                q[a] = rng.uniform(lo, hi)
            else:
                q[a] = rng.uniform(-np.pi, np.pi) if t == mujoco.mjtJoint.mjJNT_HINGE else rng.uniform(-0.5, 0.5)
    return q


def random_ctrl(m, rng):
    c = np.zeros(m.nu)
    for i in range(m.nu):
        if m.actuator_ctrllimited[i]:
            lo, hi = m.actuator_ctrlrange[i]
            # 10% outside the range to exercise clamping
            w = hi - lo
            c[i] = rng.uniform(lo - 0.1 * w, hi + 0.1 * w)
        else:
            c[i] = rng.normal(0, 1)
    return c


def exact_solve(M, b, iters=4):
    """Solution of M x = b for the given float64 M and b, to well below float64 rounding:
    iterative refinement with exact rational residuals (each pass gains about
    -log10(cond(M) eps) digits)."""
    n = len(b)
    Mf = [[Fraction(float(v)) for v in row] for row in M]
    bf = [Fraction(float(v)) for v in b]
    x = [Fraction(0)] * n
    r = np.array(b, dtype=float)
    for _ in range(iters):
        dx = np.linalg.solve(M, r)
        x = [xi + Fraction(float(di)) for xi, di in zip(x, dx)]
        res = [bf[i] - sum(Mf[i][j] * x[j] for j in range(n)) for i in range(n)]
        r = np.array([float(v) for v in res])
    return np.array([float(v) for v in x])


def states_cmd(xml, n, seed, out):
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    cols = {k: [] for k in ["qpos", "qvel", "act", "ctrl", "qfrc_applied", "xfrc_applied", "qacc_in",
                            "M", "qfrc_bias", "qfrc_passive", "qfrc_actuator", "actuator_force",
                            "qacc_smooth", "qfrc_inverse", "xpos", "subtree_com", "qfrc_smooth",
                            "qacc_exact", "mj_roundtrip"]}
    M = np.zeros((m.nv, m.nv))
    for _ in range(n):
        mujoco.mj_resetData(m, d)
        d.qpos[:] = random_qpos(m, rng)
        d.qvel[:] = rng.normal(0, 1, m.nv)
        d.act[:] = rng.normal(0, 1, m.na)
        d.ctrl[:] = random_ctrl(m, rng)
        d.qfrc_applied[:] = rng.normal(0, 10, m.nv)
        d.xfrc_applied[1:] = rng.normal(0, 5, (m.nbody - 1, 6))
        mujoco.mj_forward(m, d)
        mujoco.mj_fullM(m, d, M)
        cols["qpos"].append(d.qpos.copy())
        cols["qvel"].append(d.qvel.copy())
        cols["act"].append(d.act.copy())
        cols["ctrl"].append(d.ctrl.copy())
        cols["qfrc_applied"].append(d.qfrc_applied.copy())
        cols["xfrc_applied"].append(d.xfrc_applied.copy())
        cols["M"].append(M.copy())
        cols["qfrc_bias"].append(d.qfrc_bias.copy())
        cols["qfrc_passive"].append(d.qfrc_passive.copy())
        cols["qfrc_actuator"].append(d.qfrc_actuator.copy())
        cols["actuator_force"].append(d.actuator_force.copy())
        cols["qacc_smooth"].append(d.qacc_smooth.copy())
        cols["xpos"].append(d.xpos.copy())
        cols["subtree_com"].append(d.subtree_com.copy())
        cols["qfrc_smooth"].append(d.qfrc_smooth.copy())
        # M^-1 qfrc_smooth to beyond float64 accuracy, for conditioning-limited comparisons
        cols["qacc_exact"].append(exact_solve(M, d.qfrc_smooth))
        # inverse dynamics at a random acceleration
        qa = rng.normal(0, 1, m.nv)
        d.qacc[:] = qa
        mujoco.mj_inverse(m, d)
        cols["qacc_in"].append(qa)
        cols["qfrc_inverse"].append(d.qfrc_inverse.copy())
        # MuJoCo's own round trip forward(inverse(qacc)) = qacc: apply tau - actuator force,
        # no Cartesian wrenches
        d.xfrc_applied[:] = 0
        mujoco.mj_forward(m, d)
        d.qacc[:] = qa
        d.qfrc_applied[:] = 0
        mujoco.mj_inverse(m, d)
        tau = d.qfrc_inverse.copy()
        d.qfrc_applied[:] = tau - d.qfrc_actuator
        mujoco.mj_forward(m, d)
        cols["mj_roundtrip"].append(d.qacc.copy())
    write(out, [("n", [n])] + [(k, np.array(v)) for k, v in cols.items()])


INTEGRATORS = {"Euler": 0, "RK4": 1, "implicit": 2, "implicitfast": 3}


def traj_cmd(xml, seconds, seed, out, integrator=None, equality=False, amp=1.0):
    """Seeded contact-free trajectory. Without `equality` every constraint is disabled; with
    it only equality constraints stay on (contact, joint/tendon limits and friction loss are
    disabled) and the largest |efc_pos| of the equality rows is logged per step."""
    m = mujoco.MjModel.from_xml_path(xml)
    if equality:
        B = mujoco.mjtDisableBit
        m.opt.disableflags |= B.mjDSBL_CONTACT | B.mjDSBL_LIMIT | B.mjDSBL_FRICTIONLOSS
    else:
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    if integrator is not None:
        m.opt.integrator = INTEGRATORS[integrator]
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    mujoco.mj_resetData(m, d)
    if m.nkey:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qvel[:] = rng.normal(0, 0.5, m.nv)
    d.act[:] = rng.normal(0, 0.1, m.na)
    nstep = int(round(seconds / m.opt.timestep))
    hold = max(1, int(round(0.05 / m.opt.timestep)))
    q0, v0, a0 = d.qpos.copy(), d.qvel.copy(), d.act.copy()
    ctrls, qs, vs, acts, eqres = [], [], [], [], []
    c = amp * random_ctrl(m, rng)
    for k in range(nstep):
        if k % hold == 0:
            c = amp * random_ctrl(m, rng)
        d.ctrl[:] = c
        ctrls.append(c.copy())
        mujoco.mj_step(m, d)
        qs.append(d.qpos.copy())
        vs.append(d.qvel.copy())
        acts.append(d.act.copy())
        if equality:
            # efc_pos of the step's constraint stage, i.e. at the state before this step
            eqr = d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
            eqres.append(float(np.abs(d.efc_pos[:d.nefc][eqr]).max()) if eqr.any() else 0.0)
    # MuJoCo against itself: the same run with every initial velocity moved by one ulp. Its
    # divergence is the floor that roundoff-level differences grow to on this trajectory.
    warnings = [int(d.warning[i].number) for i in range(len(d.warning))]
    mujoco.mj_resetData(m, d)
    d.qpos[:] = q0
    d.qvel[:] = np.nextafter(v0, np.inf)
    d.act[:] = a0
    pdq, pdv = [], []
    for k in range(nstep):
        d.ctrl[:] = ctrls[k]
        mujoco.mj_step(m, d)
        pdq.append(np.abs(d.qpos - qs[k]).max())
        pdv.append(np.abs(d.qvel - vs[k]).max())
    write(out, [("nstep", [nstep]), ("integrator", [m.opt.integrator]), ("qpos0", q0), ("qvel0", v0),
                ("act0", a0), ("ctrl", np.array(ctrls)), ("qpos", np.array(qs)),
                ("qvel", np.array(vs)), ("act", np.array(acts)), ("pert_dq", pdq), ("pert_dv", pdv),
                ("warnings", warnings), ("eq_residual", eqres), ("ctrl_amp", [amp])])


def calib_cmd(xml, traj, dq, dv, out, ndir=16, seed=11):
    """MuJoCo's divergence from itself on the run recorded in `traj` when its initial state
    is perturbed once by a one-step-sized difference: qvel by `dv` times a random direction
    of unit max-norm, qpos by `dq` along another (integrated on the joint manifold). Median
    over `ndir` seeded directions of max|Δqpos| and max|Δqvel| at 1 s (or the end)."""
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    t = read(traj)
    m.opt.integrator = int(t["integrator"][0])
    nstep = int(t["nstep"][0])
    k1 = min(int(round(1.0 / m.opt.timestep)), nstep) - 1
    ctrl = t["ctrl"].reshape(nstep, m.nu) if m.nu else np.zeros((nstep, 0))
    qref = t["qpos"].reshape(nstep, m.nq)[k1]
    vref = t["qvel"].reshape(nstep, m.nv)[k1]
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    eq, ev, warned = [], [], 0
    for _ in range(ndir):
        mujoco.mj_resetData(m, d)
        d.qpos[:] = t["qpos0"]
        u = rng.uniform(-1, 1, m.nv)
        mujoco.mj_integratePos(m, d.qpos, u / np.abs(u).max(), dq)
        w = rng.uniform(-1, 1, m.nv)
        d.qvel[:] = t["qvel0"] + dv * w / np.abs(w).max()
        d.act[:] = t["act0"]
        for k in range(k1 + 1):
            d.ctrl[:] = ctrl[k]
            mujoco.mj_step(m, d)
        warned += sum(int(d.warning[i].number) for i in range(len(d.warning)))
        eq.append(np.abs(d.qpos - qref).max())
        ev.append(np.abs(d.qvel - vref).max())
    write(out, [("dq", [dq]), ("dv", [dv]), ("ndir", [ndir]), ("step", [k1]),
                ("div_q", [np.median(eq)]), ("div_v", [np.median(ev)]),
                ("div_q_all", eq), ("div_v_all", ev), ("warnings", [warned])])


GEAR_XML = """
<mujoco model="gearpair">
  <compiler angle="radian"/>
  <option timestep="{dt}" gravity="0 0 0" integrator="{integ}"/>
  <worldbody>
    <body name="g1">
      <joint name="j1" type="hinge" axis="0 0 1"/>
      <geom type="cylinder" size="0.05 0.01" mass="0.4"/>
    </body>
    <body name="g2" pos="0.2 0 0">
      <joint name="j2" type="hinge" axis="0 0 1"/>
      <geom type="cylinder" size="0.11 0.01" mass="1.3"/>
    </body>
  </worldbody>
  <equality>
    <joint joint1="j2" joint2="j1" polycoef="0 {k} 0 0 0" solref="{s0} {s1}"/>
  </equality>
</mujoco>
"""


def gear_cmd(out, ratio, omega, revs, dt, s0, s1, integ="Euler", load=0.0, damp=0.0):
    """Gear pair (q2 = k q1, k = -ratio), MuJoCo soft equality, driven by the torque
    load·(1 + sin(t)/2) on gear 1 against viscous damping damp·q̇2 on gear 2. Logs the phase error
    g = q2 - k q1 every 1/100 of the run and writes the model next to the output (`out.xml`)
    so that the same model can be loaded by the harness."""
    k = -float(ratio)
    xml = GEAR_XML.format(dt=dt, k=repr(k), s0=s0, s1=s1, integ=integ)
    with open(out + ".xml", "w") as f:
        f.write(xml)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qvel[0] = omega
    d.qvel[1] = k * omega
    T = revs * 2 * np.pi / abs(omega)
    n = int(round(T / dt))
    rec = max(1, n // 100)
    log = []
    load, damp = float(load), float(damp)
    for i in range(n):
        d.qfrc_applied[0] = load * (1.0 + 0.5 * np.sin(d.time))
        d.qfrc_applied[1] = -damp * d.qvel[1]
        mujoco.mj_step(m, d)
        if (i + 1) % rec == 0 or i == n - 1:
            log.append([d.time, d.qpos[0], d.qpos[1], d.qpos[1] - k * d.qpos[0], d.qvel[1] - k * d.qvel[0]])
    write(out, [("nstep", [n]), ("log", np.array(log))])


def timing_cmd(xml, reps=7, iters=20000):
    """MuJoCo per-call times (µs, best of reps, Python call overhead included) at a fixed
    state with all constraints disabled, matching the harness's `timing` command."""
    import time
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d = mujoco.MjData(m)
    if m.nkey:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qvel[:] = [((i * 7919) % 13) * 0.1 - 0.6 for i in range(m.nv)]
    mujoco.mj_forward(m, d)
    d.qacc[:] = [((i * 31) % 7) * 0.3 - 0.9 for i in range(m.nv)]

    def best(f, n):
        b = float("inf")
        for _ in range(reps):
            t0 = time.perf_counter()
            for _ in range(n):
                f(m, d)
            b = min(b, (time.perf_counter() - t0) / n)
        return b * 1e6

    def noop(m, d):
        pass

    rows = [("python call overhead", best(noop, iters)),
            ("kinematics + comPos", best(lambda m, d: (mujoco.mj_kinematics(m, d), mujoco.mj_comPos(m, d)), iters)),
            ("CRBA", best(mujoco.mj_crb, iters)),
            ("LᵀDL factor", best(mujoco.mj_factorM, iters)),
            ("velocities (comVel)", best(mujoco.mj_comVel, iters)),
            ("RNEA (mj_rne, given kinematics)", best(lambda m, d: mujoco.mj_rne(m, d, 1, d.qfrc_inverse), iters)),
            ("inverse dynamics (mj_inverse)", best(mujoco.mj_inverse, iters)),
            ("forward (mj_forward)", best(mujoco.mj_forward, iters // 2)),
            ("step (mj_step)", best(mujoco.mj_step, iters // 2))]
    with open("/proc/loadavg") as f:
        load = " ".join(f.read().split()[:3])
    print(f"MuJoCo {mujoco.__version__} timing {xml} (nv {m.nv}), µs, best of {reps}; load {load}")
    for k, v in rows:
        print(f"  {k:<34} {v:8.3f}")


def ctiming_cmd(xml, reps=7, iters=4000):
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
    d = mujoco.MjData(m)
    if m.nkey > 0:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qvel[:] = [((i * 7919) % 13) * 0.05 - 0.3 for i in range(m.nv)]
    d.ctrl[:] = [((i * 104729) % 11) * 0.1 - 0.5 for i in range(m.nu)]
    for _ in range(50):
        mujoco.mj_step(m, d)
    q0, v0 = d.qpos.copy(), d.qvel.copy()
    mujoco.mj_forward(m, d)
    nefc, neq = d.nefc, int(np.sum(d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY))

    def best(f, n):
        b = 1e9
        for _ in range(reps):
            t0 = time.perf_counter()
            for _ in range(n):
                f()
            b = min(b, (time.perf_counter() - t0) / n)
        return b * 1e6

    tiny = mujoco.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>")
    td = mujoco.MjData(tiny)
    over = best(lambda: mujoco.mj_kinematics(tiny, td), iters)
    fwd = best(lambda: mujoco.mj_forward(m, d), iters)

    def step():
        d.qpos[:] = q0
        d.qvel[:] = v0
        mujoco.mj_step(m, d)

    copy = best(lambda: (d.qpos.__setitem__(slice(None), q0), d.qvel.__setitem__(slice(None), v0)), iters)
    stp = best(step, iters // 4)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    fwd_off = best(lambda: mujoco.mj_forward(m, d), iters)
    with open("/proc/loadavg") as f:
        load = " ".join(f.read().split()[:3])
    print(f"MuJoCo {mujoco.__version__} constrained timing {xml} (nv {m.nv}, rows {nefc}: {neq} equality), µs, best of {reps}; load {load}")
    for k, v in [("call overhead (mj_kinematics, empty model)", over),
                 ("mj_forward, constraints off", fwd_off),
                 ("mj_forward, constraints on", fwd),
                 ("mj_step Euler, constraints on (minus state copy)", stp - copy),
                 ("iterations of the last solve", float(d.solver_niter[0]))]:
        print(f"  {k:<48} {v:8.3f}")


def cprof_cmd(xml, what, n):
    """Run one stage n times at the ctiming state (for an instruction-count profiler)."""
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
    d = mujoco.MjData(m)
    if m.nkey > 0:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qvel[:] = [((i * 7919) % 13) * 0.05 - 0.3 for i in range(m.nv)]
    d.ctrl[:] = [((i * 104729) % 11) * 0.1 - 0.5 for i in range(m.nu)]
    for _ in range(50):
        mujoco.mj_step(m, d)
    if what in ("fwdoff", "inverse", "rne", "factor"):
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    mujoco.mj_forward(m, d)
    if what in ("fwd", "fwdoff"):
        for _ in range(n):
            mujoco.mj_forward(m, d)
    elif what == "rne":
        for _ in range(n):
            mujoco.mj_rne(m, d, 1, d.qfrc_inverse)
    elif what == "factor":
        for _ in range(n):
            mujoco.mj_factorM(m, d)
    elif what == "inverse":
        for _ in range(n):
            mujoco.mj_inverse(m, d)


def loopref_cmd(xml, ctrlfile, nstep, out, integrator="Euler"):
    """Cassie hanging from a pelvis weld at the keyframe pose, contact off, the given control
    sequence (one row per hold period): MuJoCo's soft constraints. Logs per 100 steps the
    largest |efc_pos| of the connect rows, max|qvel| and warnings; stops at the first
    warning."""
    spec = mujoco.MjSpec.from_file(xml)
    m0 = spec.compile()
    d0 = mujoco.MjData(m0)
    mujoco.mj_resetDataKeyframe(m0, d0, 0)
    mujoco.mj_forward(m0, d0)
    pelvis = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, "cassie-pelvis")
    w = spec.add_equality()
    w.type = mujoco.mjtEq.mjEQ_WELD
    w.objtype = mujoco.mjtObj.mjOBJ_BODY
    w.name1 = "cassie-pelvis"
    w.name2 = "world"
    # relpose: the pelvis frame expressed in the world (body2) frame at the keyframe
    w.data[0:3] = 0.0
    w.data[3:6] = d0.xpos[pelvis]
    w.data[6:10] = d0.xquat[pelvis]
    w.data[10] = 1.0
    m = spec.compile()
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    m.opt.integrator = INTEGRATORS[integrator]
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    c = read(ctrlfile)
    hold = int(c["hold"][0])
    ctrl = c["ctrl"].reshape(-1, m.nu)
    log = []
    worst = 0.0
    for k in range(nstep):
        d.ctrl[:] = ctrl[k // hold]
        mujoco.mj_step(m, d)
        eq = d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        conn = np.abs(d.efc_pos[:d.nefc][eq][:12]).max() if eq.any() else 0.0
        worst = max(worst, conn)
        warn = sum(int(d.warning[i].number) for i in range(len(d.warning)))
        if (k + 1) % 100 == 0 or warn:
            log.append([k + 1, conn, np.abs(d.qvel).max(), warn])
        if warn or not np.all(np.isfinite(d.qvel)):
            break
    write(out, [("log", np.array(log)), ("steps", [k + 1]), ("worst_loop", [worst])])
    print(f"MuJoCo {integrator}: {k + 1} steps, warnings {warn}, max |loop efc_pos| {worst:.3e}, "
          f"final max|qvel| {np.abs(d.qvel).max():.3e}")


def contacts_cmd(xml, seconds, out, key=-1, cone=None):
    """Contact trajectory for the S5 parity runs: MuJoCo in its accuracy setting
    (tolerance 0, i.e. no early termination; 1000 iterations), from keyframe `key` (or qpos0)
    with zero controls. Tolerance 1e-15 is not enough: MuJoCo's improvement test is on the
    cost, which resolves qacc only to about sqrt(eps) where the elliptic cone is flat
    (contact_sphere elliptic, step 250: |grad| 1.1e-7 and qacc 3e-7 relative from the
    optimum at tolerance 1e-15; |grad| 1.8e-15 at tolerance 0).
    Per step: the state before the step, qacc of mj_forward, and every contact
    (32 numbers each, see `CONTACT_FIELDS`); plus a calibration run from qpos perturbed by
    1e-12 (relative) and its qpos per step."""
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.tolerance = 0.0
    m.opt.iterations = 1000
    m.opt.ls_iterations = 100
    if cone is not None:
        m.opt.cone = {"elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
                      "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL}[cone]
    d = mujoco.MjData(m)
    key = int(key)
    if key >= 0:
        mujoco.mj_resetDataKeyframe(m, d, key)
    q0, v0 = d.qpos.copy(), d.qvel.copy()
    n = int(round(float(seconds) / m.opt.timestep))
    qpos, qvel, qacc, ncon, con, iters = [], [], [], [], [], []
    for _ in range(n):
        qpos.append(d.qpos.copy())
        qvel.append(d.qvel.copy())
        mujoco.mj_forward(m, d)
        qacc.append(d.qacc.copy())
        iters.append(d.solver_niter[0])
        ncon.append(d.ncon)
        for c in d.contact[:d.ncon]:
            con.append(np.concatenate([[c.geom1, c.geom2], c.pos, c.frame, [c.dist, c.includemargin, c.dim],
                                       c.friction, c.solref, c.solreffriction, c.solimp, [c.exclude]]))
        mujoco.mj_step(m, d)
    d2 = mujoco.MjData(m)
    d2.qpos[:] = q0 * (1 + 1e-12)
    d2.qvel[:] = v0
    cal = []
    for _ in range(n):
        cal.append(d2.qpos.copy())
        mujoco.mj_step(m, d2)
    write(out, [("nstep", [n]), ("h", [m.opt.timestep]), ("cone", [int(m.opt.cone)]),
                ("qpos", qpos), ("qvel", qvel), ("qacc", qacc), ("ncon", ncon),
                ("contacts", con if con else [0.0]), ("iters", iters), ("calib_qpos", cal)])


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "model":
        model_cmd(sys.argv[2], sys.argv[3])
    elif cmd == "states":
        states_cmd(sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5])
    elif cmd == "traj":
        traj_cmd(sys.argv[2], float(sys.argv[3]), int(sys.argv[4]), sys.argv[5],
                 sys.argv[6] if len(sys.argv) > 6 else None,
                 amp=float(sys.argv[7]) if len(sys.argv) > 7 else 1.0)
    elif cmd == "loopref":
        loopref_cmd(sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5], *sys.argv[6:7])
    elif cmd == "calib":
        calib_cmd(sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), sys.argv[6])
    elif cmd == "timing":
        timing_cmd(sys.argv[2])
    elif cmd == "cprof":
        cprof_cmd(sys.argv[2], sys.argv[3], int(sys.argv[4]))
    elif cmd == "ctiming":
        ctiming_cmd(sys.argv[2])
    elif cmd == "trajeq":
        traj_cmd(sys.argv[2], float(sys.argv[3]), int(sys.argv[4]), sys.argv[5],
                 sys.argv[6] if len(sys.argv) > 6 else None, equality=True)
    elif cmd == "contacts":
        contacts_cmd(sys.argv[2], sys.argv[3], sys.argv[4], *sys.argv[5:7])
    elif cmd == "geoms":
        geoms_cmd(sys.argv[2], sys.argv[3])
    elif cmd == "gear":
        gear_cmd(sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]),
                 float(sys.argv[6]), sys.argv[7], sys.argv[8], *sys.argv[9:12])
    else:
        raise SystemExit(__doc__)
