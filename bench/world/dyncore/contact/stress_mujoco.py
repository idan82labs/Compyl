"""MuJoCo 4.1.0 on the stress scenes of `charness stress`: full mj_step time (best of 3 runs),
contacts, and the same energy figures (E = mj_energyPos + mj_energyVel).

    python -I stress_mujoco.py SCENE.xml SECONDS [keyframe]
"""
import sys, time
import numpy as np
import mujoco

xml, secs = sys.argv[1], float(sys.argv[2])
for cone in ("pyramidal", "elliptic"):
    best = None
    for rep in range(3):
        m = mujoco.MjModel.from_xml_path(xml)
        m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
        m.opt.cone = mujoco.mjtCone.mjCONE_PYRAMIDAL if cone == "pyramidal" else mujoco.mjtCone.mjCONE_ELLIPTIC
        d = mujoco.MjData(m)
        if m.nkey:
            mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        e0 = d.energy.sum()
        prev, emin, rs, rm, cs, cmax, it = e0, e0, 0.0, 0.0, 0, 0, 0
        n = int(round(secs / m.opt.timestep))
        tt = 0.0
        for _ in range(n):
            t0 = time.perf_counter()
            mujoco.mj_step(m, d)
            tt += time.perf_counter() - t0
            mujoco.mj_energyPos(m, d); mujoco.mj_energyVel(m, d)
            e = d.energy.sum()
            rs = max(rs, e - prev); emin = min(emin, e); rm = max(rm, e - emin); prev = e
            nc = int(sum(1 for i in range(d.ncon) if d.contact[i].exclude == 0)); cs += nc; cmax = max(cmax, nc)
            it += int(d.solver_niter[0])
        if best is None or tt < best[0]:
            best = (tt, n, cs, cmax, it, prev / e0, rs / abs(e0), rm / abs(e0))
    tt, n, cs, cmax, it, er, rs, rm = best
    print(f"MuJoCo {mujoco.__version__} {xml.rsplit('/', 1)[-1]} {cone}: mj_step mean {1e6 * tt / n:.1f} µs (best of 3, Python loop) | contacts mean {cs / n:.1f}, max {cmax} | iterations/step {it / n:.2f} | E_end/E0 {er:.4f} | max step rise {rs:.2e}·|E0|, max rise above running min {rm:.2e}·|E0|")
