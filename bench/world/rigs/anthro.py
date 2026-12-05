"""Anthropometric model used by the rig fixtures (pure Python, no bpy).

Segment masses, lengths and CoM fractions: de Leva 1996 Table 4 (adjusted Zatsiorsky-Seluyanov),
male reference subject 73.0 kg / 1.741 m, as tabulated in docs/world/research/R3_character_motion.md §3.1.
Foot proportions (heel 0.25 l_f behind the ankle, ball at 0.73 l_f) from R3 §9.7.

Conventions: Z up, metres, character faces -Y at rest, its left side is +X.
"""
import math

# (name, origin landmark, end landmark, mass %, CoM % from origin) -- R3 §3.1, male column.
DELEVA_MALE = [
    ("head_neck", "vertex", "c7", 6.94, 50.02),
    ("upper_trunk", "c7", "xiphoid", 15.96, 50.66),
    ("mid_trunk", "xiphoid", "omphalion", 16.33, 45.02),
    ("lower_trunk", "omphalion", "midhip", 11.17, 61.15),
    ("upper_arm.L", "shoulder.L", "elbow.L", 2.71, 57.72),
    ("forearm.L", "elbow.L", "wrist.L", 1.62, 45.74),
    ("hand.L", "wrist.L", "mcp.L", 0.61, 79.00),
    ("thigh.L", "hip.L", "knee.L", 14.16, 40.95),
    ("shank.L", "knee.L", "ankle.L", 4.33, 44.59),
    ("foot.L", "heel.L", "toe.L", 1.37, 44.15),
]
# Role that physically carries each segment (the body part the segment's mesh is weighted to).
SEGMENT_ROLE = {
    "head_neck": "head", "upper_trunk": "chest", "mid_trunk": "spine", "lower_trunk": "pelvis",
    "upper_arm": "upper_arm", "forearm": "forearm", "hand": "hand", "thigh": "thigh", "shank": "shin", "foot": "foot",
}

ROLES = ["pelvis", "spine", "chest", "neck", "head"] + [
    f"{r}.{s}" for s in "LR" for r in ("shoulder", "upper_arm", "forearm", "hand", "thigh", "shin", "foot", "toe")
]
ROLE_PARENT = {
    "pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck",
}
for _s in "LR":
    ROLE_PARENT.update({
        f"shoulder.{_s}": "chest", f"upper_arm.{_s}": f"shoulder.{_s}", f"forearm.{_s}": f"upper_arm.{_s}",
        f"hand.{_s}": f"forearm.{_s}", f"thigh.{_s}": "pelvis", f"shin.{_s}": f"thigh.{_s}",
        f"foot.{_s}": f"shin.{_s}", f"toe.{_s}": f"foot.{_s}",
    })

# Proportion sets (fractions of stature H).
VARIANTS = {
    # Adult: de Leva lengths scaled to H, trunk rescaled so that vertex height == H.
    "adult": dict(H=1.75, mass=73.0, leg=0.531, head=0.1347, sh_half=0.097, hip_half=0.051,
                  upper_arm=0.1618, forearm=0.1545, hand=0.0495, finger=0.108, foot=0.148, width=1.0),
    # Child (~7-8 years, 1.20 m / 23 kg): shorter legs and larger head relative to H.
    # Mass percentages stay de Leva adult values -> flagged as an estimate in the truth file.
    "child": dict(H=1.20, mass=23.0, leg=0.475, head=0.185, sh_half=0.095, hip_half=0.055,
                  upper_arm=0.150, forearm=0.140, hand=0.050, finger=0.105, foot=0.150, width=1.08),
}


def joints(variant="adult", arm_pose="T"):
    """Rest landmark positions for the procedural rigs. arm_pose: 'T' (horizontal) or 'A' (45 deg down)."""
    P = VARIANTS[variant]
    H = P["H"]
    leg = P["leg"] * H
    # leg partition thigh : shank : ankle height = 0.2425 : 0.2493 : 0.039 (de Leva + R3 §9.7)
    ankle_h = leg * 0.039 / 0.531
    shank = leg * 0.2493 / 0.531
    thigh = leg - ankle_h - shank
    trunk = H - leg - P["head"] * H  # mid-hip -> C7
    lpt, mpt, upt = (trunk * f for f in (145.7 / 603.3, 215.5 / 603.3, 242.1 / 603.3))
    z_mid = leg
    z_omph = z_mid + lpt
    z_xiph = z_omph + mpt
    z_c7 = z_xiph + upt
    J = {
        "midhip": (0.0, 0.0, z_mid), "omphalion": (0.0, 0.0, z_omph),
        "spine_mid": (0.0, 0.0, (z_omph + z_xiph) / 2), "xiphoid": (0.0, 0.0, z_xiph),
        "c7": (0.0, 0.0, z_c7), "neck_top": (0.0, 0.0, z_c7 + 0.3 * P["head"] * H), "vertex": (0.0, 0.0, H),
    }
    lf = P["foot"] * H
    sh_z = z_c7 - 0.035 * H
    for s, sx in (("L", 1.0), ("R", -1.0)):
        hx = sx * P["hip_half"] * H
        J[f"hip.{s}"] = (hx, 0.0, z_mid)
        J[f"knee.{s}"] = (hx, 0.0, z_mid - thigh)
        J[f"ankle.{s}"] = (hx, 0.0, ankle_h)
        J[f"heel.{s}"] = (hx, 0.25 * lf, 0.0)
        J[f"ball.{s}"] = (hx, 0.25 * lf - 0.73 * lf, 0.018 * H / 1.75)
        J[f"toe.{s}"] = (hx, 0.25 * lf - lf, 0.018 * H / 1.75)
        J[f"clav.{s}"] = (sx * 0.012 * H, 0.0, sh_z + 0.012 * H)
        shx = sx * P["sh_half"] * H
        J[f"shoulder.{s}"] = (shx, 0.0, sh_z)
        if arm_pose == "A":
            d = (sx * math.cos(math.radians(45)), 0.0, -math.sin(math.radians(45)))
        else:
            d = (sx, 0.0, 0.0)
        acc = 0.0
        for name, frac in (("elbow", P["upper_arm"]), ("wrist", P["forearm"]), ("mcp", P["hand"])):
            acc += frac * H
            J[f"{name}.{s}"] = (shx + d[0] * acc, 0.0, sh_z + d[2] * acc)
        acc2 = (P["upper_arm"] + P["forearm"] + P["finger"]) * H
        J[f"fingertip.{s}"] = (shx + d[0] * acc2, 0.0, sh_z + d[2] * acc2)
    return J


def segment_table(J, total_mass, variant="adult"):
    """Segments with mass and CoM world point (rest), from de Leva male percentages."""
    out = []
    for name, o, e, mp, cp in DELEVA_MALE:
        sides = ("L", "R") if name.endswith(".L") else (None,)
        for s in sides:
            nm = name if s is None else name[:-2] + "." + s
            oo = o if s is None else o[:-2] + "." + s
            ee = e if s is None else e[:-2] + "." + s
            po, pe = J[oo], J[ee]
            com = tuple(po[i] + (pe[i] - po[i]) * cp / 100.0 for i in range(3))
            base = name.split(".")[0]
            role = SEGMENT_ROLE[base] + ("" if s is None else "." + s)
            out.append({
                "name": nm, "role": role, "mass_frac": mp / 100.0, "mass_kg": total_mass * mp / 100.0,
                "origin": oo, "end": ee, "com_frac_from_origin": cp / 100.0, "com_rest": com,
                "source": "de Leva 1996 Table 4, male (R3 §3.1)" + (
                    "; adult percentages applied to child proportions [estimate]" if variant == "child" else ""),
            })
    return out
