"""Canned motion data for the naive baselines (R3 §6 B0). Pure numpy/scipy, no bpy.

The clip is authored ONCE on a fixed reference skeleton (adult, hip height 0.929 m, thigh 0.4244 m,
shank 0.4365 m, ankle 0.068 m) and stored as local joint rotations in the canonical frame
(T-pose, facing -Y, Z up, left = +X). Applying it to another rig reuses the rotations unchanged:
that is what "canned" means, and why stride length does not adapt to the rig.

Rotation conventions in the canonical rest frame:
  R_x(+a) swings a downward-pointing limb backwards (+Y); hip flexion is therefore negative,
  knee flexion positive. R_x(+a) on the (upward) spine leans it forward (-Y).
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation as Rot

# Canned walk cycle of R3 §6 B0: fixed 0.70 m step, 1.07 s stride.
STEP_M = 0.70
STRIDE_S = 1.07
STANCE = 0.6
# Reference (authoring) skeleton
REF = dict(hip_h=0.929, thigh=0.4244, shank=0.4365, ankle_h=0.068, heel_back=0.065, toe_fwd=0.194, toe_z=0.018,
           hip_half=0.089, com_h=0.95)

I = Rot.identity()


def rx(deg):
    return Rot.from_euler("x", deg, degrees=True)


def ry(deg):
    return Rot.from_euler("y", deg, degrees=True)


def rz(deg):
    return Rot.from_euler("z", deg, degrees=True)


def between(a, b):
    """Minimal rotation taking direction a to direction b."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b)
    s = np.linalg.norm(v)
    c = float(np.dot(a, b))
    if s < 1e-9:
        if c > 0:
            return Rot.identity()
        ax = np.cross(a, [1, 0, 0])
        if np.linalg.norm(ax) < 1e-6:
            ax = np.cross(a, [0, 1, 0])
        return Rot.from_rotvec(ax / np.linalg.norm(ax) * math.pi)
    return Rot.from_rotvec(v / s * math.atan2(s, c))


def arm_down(side, swing_deg=0.0, elbow_deg=12.0, abduct_deg=12.0):
    """Arms hanging at the side (from T-pose), swung sagittally by swing_deg (+ = backwards)."""
    sx = 1.0 if side == "L" else -1.0
    q_ua = rx(swing_deg) * ry(sx * (90.0 - abduct_deg))
    q_fa = rz(-sx * elbow_deg)
    return {f"upper_arm.{side}": q_ua, f"forearm.{side}": q_fa}


def arm_point(side, direction, elbow_deg=0.0):
    """Upper arm pointing along `direction` (canonical frame), elbow flexed forward/up by elbow_deg."""
    sx = 1.0 if side == "L" else -1.0
    q_ua = between([sx, 0, 0], direction)
    q_fa = rz(-sx * elbow_deg)
    return {f"upper_arm.{side}": q_ua, f"forearm.{side}": q_fa}


def _foot_low(p_deg):
    """Ankle height needed so the lowest foot point touches z=0 when the foot is pitched p (toes down +)."""
    p = math.radians(p_deg)
    toe = -(REF["ankle_h"] - REF["toe_z"]) * math.cos(p) - REF["toe_fwd"] * math.sin(p)
    heel = -REF["ankle_h"] * math.cos(p) + REF["heel_back"] * math.sin(p)
    return -min(toe, heel)


def _leg_ik(fwd, up):
    """Planar 2-link IK on the reference skeleton: ankle at (fwd ahead of hip, up relative to hip)."""
    l1, l2 = REF["thigh"], REF["shank"]
    y, z = -fwd, up  # canonical: forward is -Y
    d = min(math.hypot(y, z), l1 + l2 - 1e-6)
    at = math.atan2(y, -z)
    p1 = math.acos(max(-1, min(1, (l1 * l1 + d * d - l2 * l2) / (2 * l1 * d))))
    p2 = math.acos(max(-1, min(1, (l2 * l2 + d * d - l1 * l1) / (2 * l2 * d))))
    a_th = at - p1
    a_sh = at + p2
    return a_th, a_sh


HEEL_STRIKE_AHEAD = 0.33  # ankle ahead of the hip at heel strike (stance travel is 0.6 * 1.4 = 0.84 m)


BALL_FWD, BALL_UP = 0.124, 0.018   # reference ball (MTP) joint relative to the ankle / to the ground


def _ball_pivot(p_deg):
    """(forward, up) of the ankle relative to the ball joint when the foot is pitched p (toes down +) about it."""
    p = math.radians(p_deg)
    hz = REF["ankle_h"] - BALL_UP
    return -BALL_FWD * math.cos(p) + hz * math.sin(p), BALL_UP + BALL_FWD * math.sin(p) + hz * math.cos(p)


def _leg_state(phi):
    """(ankle forward offset from hip, ankle height above ground, foot pitch deg, toe angle deg) at leg phase phi.

    Stance: the ball joint is fixed in the world; after heel-off the foot rolls about it and the toes stay flat
    (toe angle = -pitch), so no sole point moves while it carries load."""
    stride = 2 * STEP_M
    phi = phi % 1.0
    if phi < STANCE:
        ball = HEEL_STRIKE_AHEAD + BALL_FWD - stride * phi
        heel_off = max(0.0, (phi - 0.35) / (STANCE - 0.35))
        p = 35.0 * heel_off ** 2
        df, h = _ball_pivot(p)
        return ball + df, h, p, -p
    u = (phi - STANCE) / (1 - STANCE)
    ball_end = HEEL_STRIKE_AHEAD + BALL_FWD - stride * STANCE
    df, h_e = _ball_pivot(35.0)
    s_e = ball_end + df
    # world-frame swing: Hermite from the toe-off state to heel strike with root-relative velocity equal to
    # minus the walking speed at both ends (the foot leaves and lands at rest in the world)
    e = u * u * u * (10 - 15 * u + 6 * u * u)
    m = -(1 - STANCE) * stride
    s = s_e + (HEEL_STRIKE_AHEAD - s_e) * e + m * (u - e)
    p = 35.0 * (1 - u) ** 2 - 8.0 * math.sin(math.pi * u) * u
    # ankle lift peaks early in swing (heel folds up behind, as in recorded gait), zero at touchdown
    lift = 0.18 * 27.0 / 4.0 * u * (1 - u) ** 2
    h = h_e * (1 - e) + _foot_low(p) * e + lift
    return s, h, p, -35.0 * (1 - e)


def _cop_path(phi):
    """Centre of pressure a recorded walk would show, in the root frame (lateral +X=left, forward), at phase phi.

    Single support: CoP rolls from 2 cm behind the ankle to 12 cm ahead of it on the stance foot.
    Double support: linear hand-over from the trailing foot's CoP to the leading foot's."""
    def foot_cop(side_off, ph):
        s, _, _, _ = _leg_state(ph + side_off)
        q = ((ph + side_off) % 1.0) / STANCE
        return s + (-0.02 + 0.14 * min(max(q, 0.0), 1.0))
    ds = 1.0 - STANCE                    # each double-support window lasts (STANCE - 0.5) of the cycle
    dsw = STANCE - 0.5
    phi = phi % 1.0
    # left stance [0, STANCE), right stance [0.5, 0.5 + STANCE)
    if phi < dsw:                        # DS: right (trailing) -> left (leading)
        w = phi / dsw
        fa, la = foot_cop(0.5, phi), -REF["hip_half"]
        fb, lb = foot_cop(0.0, phi), REF["hip_half"]
    elif phi < 0.5:                      # SS left
        return REF["hip_half"], foot_cop(0.0, phi)
    elif phi < 0.5 + dsw:                # DS: left -> right
        w = (phi - 0.5) / dsw
        fa, la = foot_cop(0.0, phi), REF["hip_half"]
        fb, lb = foot_cop(0.5, phi), -REF["hip_half"]
    else:                                # SS right
        return -REF["hip_half"], foot_cop(0.5, phi)
    _ = ds
    return (1 - w) * la + w * lb, (1 - w) * fa + w * fb


def _pelvis_sway(n=240):
    """Periodic pelvis offset (lateral, forward) of the canned clip, in the root frame.

    A recorded walk carries the pelvis sway and speed modulation that keep its centre of pressure on the
    stance foot; an authored synthetic cycle without them would make B0 fail ZMP for a reason that is a
    property of the clip, not of B0's rules. The offset is the periodic linear-inverted-pendulum CoM for
    the CoP path above at the clip's own cadence: X(k) = P(k) / (1 + (h/g) w_k^2), mean removed
    (the root carries the mean)."""
    ph = np.arange(n) / n
    cop = np.array([_cop_path(f) for f in ph])
    w = 2 * math.pi * np.fft.rfftfreq(n, d=STRIDE_S / n)
    out = np.empty_like(cop)
    for j in range(2):
        F = np.fft.rfft(cop[:, j])
        F = F / (1.0 + REF["com_h"] / 9.81 * w ** 2)
        F[0] = 0.0
        F[6:] = 0.0                       # keep it smooth (first five harmonics)
        out[:, j] = np.fft.irfft(F, n)
    return out


_SWAY = _pelvis_sway()


def sway(phase):
    """(lateral, forward) pelvis offset in metres on the reference skeleton at cycle phase."""
    n = len(_SWAY)
    x = (phase % 1.0) * n
    i = int(x)
    return _SWAY[i % n] * (1 - (x - i)) + _SWAY[(i + 1) % n] * (x - i)


def _hip_curve(n=240, acc_max=3.0):
    """Mid-hip height over the cycle: the highest step-frequency sinusoid (c + a cos 2w + b sin 2w) that keeps
    every stance ankle reachable, with vertical acceleration bounded by acc_max (Earth walking CoM peaks at
    about 0.3 g, R3 §6 S10). Solved as a 3-variable LP; the swing foot is not a constraint (its knee folds)."""
    from scipy.optimize import linprog
    reach = REF["thigh"] + REF["shank"]
    ph = np.arange(n) / n
    lim = np.empty(n)
    for i, f in enumerate(ph):
        m = 9.0
        dx, dy = sway(f)
        for off in (0.0, 0.5):
            if (f + off) % 1.0 >= STANCE:
                continue
            s, h, _, _ = _leg_state(f + off)
            s = s - dy
            m = min(m, h + math.sqrt(max(reach ** 2 - s * s - dx * dx, 0.0)) * 0.985)
        lim[i] = m
    w = 4 * math.pi * ph
    amax = acc_max / (4 * math.pi / STRIDE_S) ** 2 / math.sqrt(2)
    r = linprog([-1.0, 0.0, 0.0], A_ub=np.c_[np.ones(n), np.cos(w), np.sin(w)], b_ub=lim,
                bounds=[(0.0, 2.0), (-amax, amax), (-amax, amax)], method="highs")
    c, a, b = r.x
    return c + a * np.cos(w) + b * np.sin(w)


_HIP = _hip_curve()


def walk_pose(phase):
    """Canned in-place walk at cycle phase in [0,1).

    Returns (Q dict, mid-hip height ratio to rest, (lateral, forward) pelvis offset in reference metres)."""
    n = len(_HIP)
    x = (phase % 1.0) * n
    i = int(x)
    hip = _HIP[i % n] * (1 - (x - i)) + _HIP[(i + 1) % n] * (x - i)
    dx, dy = sway(phase)
    Q = {}
    for side, off in (("L", 0.0), ("R", 0.5)):
        s, h, p, toe = _leg_state(phase + off)
        reach = (REF["thigh"] + REF["shank"]) * 0.995
        need = math.sqrt(max(reach ** 2 - (s - dy) ** 2 - dx * dx, 1e-6))
        if (phase + off) % 1.0 >= STANCE:   # swing foot: lift it rather than over-stretch the leg (knee folds)
            h = max(h, hip - need)
        up = h - hip
        beta = math.atan2(dx, -up)        # tilt the leg plane so the foot stays under its own track
        a_th, a_sh = _leg_ik(s - dy, up / math.cos(beta))
        Q[f"thigh.{side}"] = Rot.from_euler("y", beta) * rx(math.degrees(a_th))
        Q[f"shin.{side}"] = rx(math.degrees(a_sh - a_th))
        Q[f"foot.{side}"] = rx(-math.degrees(a_sh)) * Rot.from_euler("y", -beta) * rx(p)
        Q[f"toe.{side}"] = rx(toe)
        arm_ph = phase + off
        swing = 18.0 * math.cos(2 * math.pi * arm_ph)
        Q.update(arm_down(side, swing, 14.0 + 10.0 * max(0.0, -math.cos(2 * math.pi * arm_ph))))
    Q["spine"] = rx(3.0)
    return Q, hip / REF["hip_h"], (dx, dy)


def idle_pose():
    Q = {}
    Q.update(arm_down("L"))
    Q.update(arm_down("R"))
    return Q, 1.0


def sit_pose():
    Q = {"thigh.L": rx(-90), "thigh.R": rx(-90), "shin.L": rx(90), "shin.R": rx(90), "spine": rx(8), "chest": rx(4)}
    for s in "LR":
        Q.update(arm_point(s, [0.25 if s == "L" else -0.25, -0.55, -0.8], elbow_deg=35))
    return Q


def _ground_ratio(thigh_deg, knee_deg, foot_deg):
    """Mid-hip height ratio (to rest) at which a leg posed rx(thigh), rx(knee), rx(foot) just touches the ground
    with its lowest sole point -- so the authored key poses stand on the floor (no built-in penetration)."""
    a = math.radians(thigh_deg)
    b = math.radians(thigh_deg + knee_deg)
    h = REF["thigh"] * math.cos(a) + REF["shank"] * math.cos(b) + _foot_low(thigh_deg + knee_deg + foot_deg)
    return h / REF["hip_h"]


def crouch_pose(depth=1.0):
    """Jump preparation / landing crouch. depth scales the flexion. Returns (Q, mid-hip height ratio)."""
    hf, kf = 55 * depth, 95 * depth
    Q = {"thigh.L": rx(-hf), "thigh.R": rx(-hf), "shin.L": rx(kf), "shin.R": rx(kf),
         "foot.L": rx(hf - kf), "foot.R": rx(hf - kf), "spine": rx(20 * depth), "chest": rx(10 * depth)}
    for s in "LR":
        Q.update(arm_down(s, 35 * depth, 20))
    return Q, _ground_ratio(-hf, kf, hf - kf)


def extend_pose():
    Q = {"foot.L": rx(15), "foot.R": rx(15)}
    for s in "LR":
        Q.update(arm_point(s, [0.2 if s == "L" else -0.2, -0.7, 0.68], elbow_deg=10))
    return Q, _ground_ratio(0.0, 0.0, 15.0)


def tuck_pose():
    Q = {"thigh.L": rx(-45), "thigh.R": rx(-45), "shin.L": rx(70), "shin.R": rx(70), "foot.L": rx(-25), "foot.R": rx(-25),
         "spine": rx(10)}
    for s in "LR":
        Q.update(arm_point(s, [0.3 if s == "L" else -0.3, -0.8, 0.2], elbow_deg=25))
    return Q, 0.92


def reach_pose(side="R"):
    Q = {"spine": rx(12), "chest": rx(8)}
    Q.update(arm_point(side, [0.0, -math.cos(math.radians(35)), -math.sin(math.radians(35))], elbow_deg=0))
    Q.update(arm_down("L" if side == "R" else "R"))
    return Q, 1.0


def push_upper():
    Q = {"spine": rx(10), "chest": rx(4)}
    for s in "LR":
        Q.update(arm_point(s, [0.12 if s == "L" else -0.12, -1.0, -0.12], elbow_deg=25))
    return Q


def carry_upper():
    Q = {"spine": rx(4), "chest": rx(-4)}
    for s in "LR":
        Q.update(arm_point(s, [0.2 if s == "L" else -0.2, -0.75, -0.65], elbow_deg=40))
    return Q


def grab_pose():
    """Lean over a box at about waist height, arms forward-down."""
    Q = {"spine": rx(25), "chest": rx(10), "thigh.L": rx(-10), "thigh.R": rx(-10), "shin.L": rx(20), "shin.R": rx(20),
         "foot.L": rx(-10), "foot.R": rx(-10)}
    for s in "LR":
        Q.update(arm_point(s, [0.18 if s == "L" else -0.18, -0.55, -0.82], elbow_deg=20))
    return Q, _ground_ratio(-10.0, 20.0, -10.0)


def smoothstep(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)
