"""Second-round referee measurements (verifier's own code; `measure_indep.py` stays unchanged).

    python -I measure_more.py <fig.json> <acromial_height_m>

Definitions (from the ANSUR II measurement descriptions, written before looking at results):
  chest_max      largest convex perimeter of the trunk loop between 0.68 and 0.78 of stature
                 (the nipple/bust level lies in this band for adults), below the level where
                 the A-pose arms join the trunk loop
  waist_navel    convex perimeter of the trunk loop at the navel; the navel is the front-midline
                 vertex most recessed relative to the skin within 1 cm of its height, between
                 0.56 and 0.64 of stature (ANSUR: waist circumference at omphalion)
  buttock        convex perimeter of the trunk loop at the level of the most posterior buttock
                 point, crotch to crotch + 25 cm
  thigh          largest left-leg loop perimeter from crotch − 6 cm to crotch − 1 cm
                 (just below the gluteal furrow)
  calf           largest left-leg loop perimeter between 12 % and 26 % of stature (below the
                 knee, above the ankle)
  bideltoid_down arms hanging straight down (upper arms rotated about the shoulder joint with
                 the verifier's own dual-quaternion skinning): widest x-extent from 15 cm below
                 to 5 cm above the shoulder joints
  sitting        hips flexed until the thighs are horizontal and knees until the shanks are
                 vertical (own skinning, pelvis upright): vertex to the lowest point of the
                 trunk and thighs, no soft-tissue compression
  chest_bust     convex perimeter of the trunk loop at the most anterior chest point 0.68–0.76
                 of stature, 3–15 cm off the midline (ANSUR: at the nipples / bustpoints)
  chest_at_person_height, waist_at_person_height
                 the trunk loop's convex perimeter at the person's own surveyed chest height
                 and omphalion (waist) height, when the caller passes them
  acromion_dz    on the top-of-shoulder profile below, the skin height at x = the person's
                 biacromial / 2 minus the person's acromial height (does the skin pass through
                 the survey's own acromion point?)
  biacromial_ah  third shoulder measurement, independent of both landmark rules: the survey's
                 own acromial height locates the acromion vertically; on each side's top-of-
                 shoulder profile (coronal slab ±1.5 cm through the shoulder joint, 2 mm bins,
                 highest skin point per bin) the acromion is the most lateral point still at or
                 above that height; breadth = horizontal distance between the two
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from deform_indep import Rig  # noqa: E402  (own skinning)
from measure_indep import Slicer, tris_of  # noqa: E402


def rot_between(a, b):
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    ax = np.cross(a, b)
    s = np.linalg.norm(ax)
    ang = np.degrees(np.arctan2(s, a @ b))
    if s < 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    ax = ax / s
    return [float(ax[0]), float(ax[1]), float(ax[2]), float(ang)]


def leg_loop_perimeter(sl, z):
    """Left leg section; where the thighs touch (one loop across x = 0) its x > 0 half."""
    best = 0.0
    for L in sl.loops(z):
        if L[:, 0].max() <= 0.005:
            continue
        P = L[L[:, 0] > 0.0] if L[:, 0].min() < 0.0 else L
        if len(P) >= 3:
            best = max(best, Slicer.hull_perimeter(P))
    return best


def profile_z_at(profiles, x):
    """Mean over both sides of the top-of-shoulder skin height at |x| (2 mm bins)."""
    b = int(np.floor(x / 0.002))
    zs = []
    for prof in profiles.values():
        near = [prof[k] for k in (b - 1, b, b + 1) if k in prof]
        if near:
            zs.append(max(near))
    return float(np.mean(zs)) if zs else float("nan")


def measure(doc, acromial_height, chest_height=None, omphalion_height=None):
    V = np.asarray(doc["vertices"], float)
    T = tris_of(doc["faces"])
    B = {b["name"]: b for b in doc["bones"]}
    H = lambda n: np.asarray(B[n]["head"], float)
    lo, hi = V[:, 2].min(), V[:, 2].max()
    st = hi - lo
    sl = Slicer(V, T)
    out = {}
    # crotch (as in measure_indep): lowest midline hit 30–60 % of stature
    mid = V[(np.abs(V[:, 0]) < 1e-6) & (V[:, 2] > lo + 0.3 * st) & (V[:, 2] < lo + 0.6 * st)]
    zc = mid[:, 2].min() if len(mid) else lo + 0.47 * st

    per = lambda z: (lambda L: Slicer.hull_perimeter(L) if L is not None else np.nan)(sl.midline_loop(z))
    # stop where the arms join the trunk loop (A-pose armpit): loop wider than 1.25 × the
    # loop at 0.66 of stature
    w0 = (lambda L: L[:, 0].max() - L[:, 0].min())(sl.midline_loop(lo + 0.66 * st))
    chest = []
    for z in np.linspace(lo + 0.68 * st, lo + 0.78 * st, 21):
        L = sl.midline_loop(z)
        if L is not None and L[:, 0].max() - L[:, 0].min() < 1.25 * w0:
            chest.append(Slicer.hull_perimeter(L))
    out["chest_max"] = max(chest) if chest else np.nan
    # chest at the bust point: the most anterior trunk skin point 0.68–0.76 of stature,
    # 3–15 cm off the midline (nipple / bustpoint), convex perimeter of the trunk loop there
    bm = (V[:, 2] > lo + 0.68 * st) & (V[:, 2] < lo + 0.76 * st) & (np.abs(V[:, 0]) > 0.03) & (np.abs(V[:, 0]) < 0.15)
    zb_ = V[bm][np.argmin(V[bm][:, 1]), 2]
    out["bust_height_ratio"] = (zb_ - lo) / st
    out["chest_bust"] = per(zb_)
    # at the person's own surveyed landmark heights (ANSUR chest height, waist height at
    # omphalion), when given: the most direct site match
    if chest_height is not None:
        out["chest_at_person_height"] = per(lo + chest_height)
    if omphalion_height is not None:
        out["waist_at_person_height"] = per(lo + omphalion_height)
    # navel: the front-midline vertex most recessed relative to the skin within 1 cm of its
    # height (the navel ring sits a few mm in front of its centre)
    m = (np.abs(V[:, 0]) < 0.006) & (V[:, 2] > lo + 0.55 * st) & (V[:, 2] < lo + 0.65 * st)
    P = V[m]
    P = P[P[:, 1] < np.median(P[:, 1])]  # front half
    best = (-np.inf, lo + 0.6 * st)
    for p in P[np.abs(P[:, 0]) < 1e-6]:
        if not (lo + 0.56 * st < p[2] < lo + 0.64 * st):
            continue
        near = P[np.abs(P[:, 2] - p[2]) < 0.01]
        dent = p[1] - near[:, 1].min()
        if dent > best[0]:
            best = (dent, p[2])
    zn = best[1]
    out["navel_height_ratio"] = (zn - lo) / st
    out["waist_navel"] = per(zn)
    # buttock: most posterior point of the midline loop region
    zz = np.linspace(zc + 0.01, zc + 0.25, 49)
    back = []
    for z in zz:
        L = sl.midline_loop(z)
        back.append(L[:, 1].max() if L is not None else -np.inf)
    zb = zz[int(np.argmax(back))]
    out["buttock"] = per(zb)
    out["thigh"] = max(leg_loop_perimeter(sl, z) for z in np.linspace(zc - 0.06, zc - 0.01, 11))
    out["calf"] = max(leg_loop_perimeter(sl, z) for z in np.linspace(lo + 0.12 * st, lo + 0.26 * st, 29))

    rig = Rig(doc)
    # arms down
    pose = {}
    for s in "LR":
        gh, el = H(f"upperarm01.{s}"), H(f"lowerarm01.{s}")
        pose[f"upperarm01.{s}"] = rot_between(el - gh, np.array([0, 0, -1.0]))
    P = rig.dqs(pose)
    ghz = 0.5 * (H("upperarm01.L")[2] + H("upperarm01.R")[2])
    band = P[(P[:, 2] > ghz - 0.15) & (P[:, 2] < ghz + 0.05)]
    out["bideltoid_down"] = band[:, 0].max() - band[:, 0].min()
    # seated
    pose = {}
    for s in "LR":
        hp, kn, an = H(f"upperleg01.{s}"), H(f"lowerleg01.{s}"), H(f"foot.{s}")
        thigh = kn - hp
        pose[f"upperleg01.{s}"] = rot_between(thigh, np.array([thigh[0], -abs(thigh[2]) - abs(thigh[1]), 0.0]))
        # shank vertical, expressed after the thigh rotation: rotate shank direction (as moved
        # by the hip rotation) to straight down
        ax = np.asarray(pose[f"upperleg01.{s}"][:3]); ang = np.radians(pose[f"upperleg01.{s}"][3])
        shank = an - kn
        Rk = (np.cos(ang) * np.eye(3) + np.sin(ang) * np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
              + (1 - np.cos(ang)) * np.outer(ax, ax))
        pose[f"lowerleg01.{s}"] = rot_between(Rk @ shank, np.array([0, 0, -1.0]))
    Ps = rig.dqs(pose)
    keep = V[:, 2] > zc - 0.25  # trunk, head, arms, upper thighs (rest positions)
    keep &= ~((np.abs(V[:, 0]) > 0.25) & (V[:, 2] < ghz - 0.3))  # hands hang beside the thighs
    out["sitting"] = Ps[:, 2].max() - Ps[keep, 2].min()
    out["stature_minus_crotch"] = st - (zc - lo)
    # acromial-height shoulder points
    xs = {}
    profiles = {}
    zah = lo + acromial_height
    for s, sign in (("L", 1.0), ("R", -1.0)):
        gh = H(f"upperarm01.{s}")
        Q = V[(np.abs(V[:, 1] - gh[1]) < 0.015) & (V[:, 0] * sign > 0.06) & (V[:, 2] > gh[2] - 0.02)]
        xb = np.floor(Q[:, 0] * sign / 0.002).astype(int)
        top = {}
        for b, z in zip(xb, Q[:, 2]):
            top[b] = max(top.get(b, -np.inf), z)
        profiles[s] = {int(b): float(z - lo) for b, z in top.items()}
        ok = [b for b, z in top.items() if z >= zah]
        xs[s] = (max(ok) + 0.5) * 0.002 if ok else np.nan
    out["biacromial_ah"] = xs["L"] + xs["R"]
    out["_profiles"] = profiles
    out["acromial_height_used"] = acromial_height
    return out


if __name__ == "__main__":
    print(json.dumps(measure(json.load(open(sys.argv[1])), float(sys.argv[2])), indent=1))
