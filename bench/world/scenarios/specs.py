"""World-Bench T4 scenario parameters (R3 §6, S1-S12). Pure Python: no bpy.

Every scenario is a function of a seed. Seed 0 is the nominal R3 §6 setup; other seeds jitter the
parameters with numpy's PCG64 (deterministic). The returned spec drives both the .blend builder and the
engine-agnostic task.json.
"""
import math

import numpy as np

G_EARTH = 9.81
G_MOON = 1.62

SCENARIOS = [
    "S1_flat_walk", "S2_turns", "S3_stairs_up", "S4_stairs_down", "S5_step_over", "S6_sit_stand",
    "S7_reach_cup", "S8_jump_down", "S9_push_crate", "S10_lunar_walk", "S11_carry_box",
    "S12_jump_up_earth", "S12_jump_up_moon",
]
# R3 §6 "Key metrics" column, mapped to the verifier's metric ids.
KEY_METRICS = {
    "S1_flat_walk": ["M1_skate", "M8_grf", "M14_gait_gravity"],
    "S2_turns": ["M1_skate", "M13_task"],
    "S3_stairs_up": ["M2_penetration", "M3_float", "M5_zmp", "M13_task"],
    "S4_stairs_down": ["M2_penetration", "M3_float", "M5_zmp", "M8_grf"],
    "S5_step_over": ["M2_penetration", "M13_task"],
    "S6_sit_stand": ["M2_penetration", "M3_float", "M5_zmp", "M13_task"],
    "S7_reach_cup": ["M13_task", "M5_zmp"],
    "S8_jump_down": ["M4_ballistic", "M8_grf", "M3_float"],
    "S9_push_crate": ["M5_zmp", "M15_props", "M1_skate"],
    "S10_lunar_walk": ["M4_ballistic", "M7u_unilateral", "M14_gait_gravity"],
    "S11_carry_box": ["M5_zmp", "M13_task", "M15_props"],
    "S12_jump_up_earth": ["M4_ballistic", "M8_grf", "M14_gait_gravity"],
    "S12_jump_up_moon": ["M4_ballistic", "M8_grf", "M14_gait_gravity"],
}


def _j(rng, seed, nominal, spread):
    return float(nominal) if seed == 0 else float(nominal + rng.uniform(-spread, spread))


def heading_yaw(dx, dy):
    """Yaw of a character that faces -Y at rest so that it faces (dx, dy)."""
    return math.atan2(dx, -dy)


def spec(name, seed=0):
    rng = np.random.default_rng(np.random.PCG64(1000 + seed * 97 + SCENARIOS.index(name)))
    g = G_MOON if ("lunar" in name or name.endswith("moon")) else G_EARTH
    S = {"scenario": name, "seed": seed, "gravity": [0.0, 0.0, -g], "fps": 30, "objects": [],
         "start": {"position": [0.0, 0.0, 0.0], "heading_rad": 0.0}}
    obj = S["objects"]

    if name in ("S1_flat_walk", "S10_lunar_walk"):
        d = _j(rng, seed, 6.0 if name.startswith("S1") else 10.0, 0.5)
        S["goal"] = {"type": "walk_to", "position": [0.0, -d, 0.0], "tolerance_m": 0.25, "support": "floor"}
        S["description"] = (f"Walk straight ahead {d:.2f} m on flat ground to the goal mark and stop there standing."
                            + (" The scene is on the Moon (gravity 1.62 m/s^2)." if g < 5 else ""))
        S["duration_hint_s"] = round(d / 1.0 + 2.0, 1)
        S["path"] = [[0, 0], [0, -d]]
    elif name == "S2_turns":
        a = _j(rng, seed, 3.0, 0.3)
        b = _j(rng, seed, 3.0, 0.3)
        S["goal"] = {"type": "walk_to", "waypoints": [[0.0, -a, 0.0], [b, -a, 0.0]], "position": [b, -a, 0.0],
                     "final_heading_rad": heading_yaw(-1, 0), "tolerance_m": 0.25, "heading_tolerance_rad": 0.35,
                     "support": "floor"}
        S["description"] = (f"Walk {a:.2f} m ahead to the corner mark, turn left 90 degrees, walk {b:.2f} m to the "
                            "goal mark, stop, then turn around 180 degrees in place and stand.")
        S["duration_hint_s"] = round((a + b) / 1.0 + 4.0, 1)
        S["path"] = [[0, 0], [0, -a], [b, -a]]
    elif name in ("S3_stairs_up", "S4_stairs_down"):
        riser = _j(rng, seed, 0.17, 0.015)
        tread = _j(rng, seed, 0.28, 0.02)
        n = 5
        y0 = -1.2
        boxes = []
        for k in range(1, n):
            boxes.append(([0.0, y0 - (k - 0.5) * tread, k * riser / 2], [1.2, tread, k * riser]))
        land_y0 = y0 - (n - 1) * tread
        boxes.append(([0.0, land_y0 - 0.75, n * riser / 2], [1.2, 1.5, n * riser]))
        obj.append({"name": "stairs", "kind": "boxes", "boxes": boxes, "static": True, "role": "stairs",
                    "color": [0.62, 0.6, 0.56, 1], "friction": 0.8,
                    "info": {"steps": n, "riser_m": riser, "tread_m": tread, "first_riser_y": y0,
                             "top_height_m": n * riser, "landing_y_range": [land_y0 - 1.5, land_y0]}})
        top = [0.0, land_y0 - 0.6, n * riser]
        bottom = [0.0, 0.0, 0.0]
        if name == "S3_stairs_up":
            S["goal"] = {"type": "walk_to", "position": top, "tolerance_m": 0.25, "support": "stairs"}
            S["description"] = (f"Walk forward and climb the {n}-step staircase (riser {riser:.3f} m, tread "
                                f"{tread:.3f} m) and stop standing on the top landing at the goal mark.")
            S["path"] = [[0, 0], [0, top[1]]]
        else:
            S["start"] = {"position": top, "heading_rad": heading_yaw(0, 1)}
            S["goal"] = {"type": "walk_to", "position": bottom, "tolerance_m": 0.25, "support": "floor"}
            S["description"] = (f"Starting on the top landing, walk down the {n}-step staircase (riser {riser:.3f} m, "
                                f"tread {tread:.3f} m) and stop standing on the floor at the goal mark.")
            S["path"] = [[0, top[1]], [0, 0]]
        S["duration_hint_s"] = 8.0
    elif name == "S5_step_over":
        r = _j(rng, seed, 0.125, 0.02)
        y = _j(rng, seed, -3.0, 0.3)
        obj.append({"name": "log", "kind": "cylinder", "p0": [-0.9, y, r], "p1": [0.9, y, r], "radius": r,
                    "static": True, "role": "obstacle", "color": [0.45, 0.3, 0.18, 1], "friction": 0.6,
                    "info": {"height_m": 2 * r}})
        S["goal"] = {"type": "walk_to", "position": [0.0, -6.0, 0.0], "tolerance_m": 0.25, "support": "floor"}
        S["description"] = (f"Walk 6 m straight ahead to the goal mark. A log ({2 * r:.2f} m high) lies across the "
                            "path; step over it without touching it.")
        S["duration_hint_s"] = 8.0
        S["path"] = [[0, 0], [0, -6.0]]
    elif name == "S6_sit_stand":
        h = _j(rng, seed, 0.45, 0.04)
        front = 0.185 + (0 if seed == 0 else float(rng.uniform(-0.03, 0.05)))
        depth, width, t = 0.45, 0.46, 0.04
        cy = front + depth / 2
        boxes = [([0.0, cy, h - t / 2], [width, depth, t]),
                 ([0.0, front + depth - 0.02, h + 0.25], [width, 0.04, 0.42])]
        for sx in (-1, 1):
            for sy in (-1, 1):
                boxes.append(([sx * (width / 2 - 0.03), cy + sy * (depth / 2 - 0.03), (h - t) / 2], [0.04, 0.04, h - t]))
        obj.append({"name": "chair", "kind": "boxes", "boxes": boxes, "static": True, "role": "chair",
                    "color": [0.5, 0.33, 0.2, 1], "friction": 0.6,
                    "info": {"seat_height_m": h, "seat_center": [0.0, cy, h], "seat_size_m": [width, depth],
                             "seat_front_y": front, "facing": [0, -1]}})
        S["goal"] = {"type": "sit_then_stand", "seat_object": "chair", "seat_point": [0.0, cy, h],
                     "seat_size_m": [width, depth], "min_hold_s": 1.0, "support": "floor"}
        S["description"] = (f"The chair (seat height {h:.2f} m) is directly behind you. Sit down on the seat, stay "
                            "seated for at least 1 s, then stand up again in place.")
        S["duration_hint_s"] = 7.0
        S["path"] = [[0, 0], [0, cy]]
    elif name == "S7_reach_cup":
        th = _j(rng, seed, 0.75, 0.04)
        inset = _j(rng, seed, 0.50, 0.05)
        cx = _j(rng, seed, -0.15, 0.1)
        edge = -1.8
        tw, td, tt = 1.2, 0.9, 0.04
        boxes = [([0.0, edge - td / 2, th - tt / 2], [tw, td, tt])]
        for sx in (-1, 1):
            for sy in (-1, 1):
                boxes.append(([sx * (tw / 2 - 0.05), edge - td / 2 + sy * (td / 2 - 0.05), (th - tt) / 2], [0.05, 0.05, th - tt]))
        obj.append({"name": "table", "kind": "boxes", "boxes": boxes, "static": True, "role": "table",
                    "color": [0.55, 0.4, 0.28, 1], "friction": 0.5,
                    "info": {"top_height_m": th, "near_edge_y": edge, "size_m": [tw, td]}})
        cr, ch = 0.04, 0.10
        cup = [cx, edge - inset, th]
        obj.append({"name": "cup", "kind": "cylinder", "p0": cup, "p1": [cx, cup[1], th + ch], "radius": cr,
                    "static": False, "role": "prop", "mass_kg": 0.3, "color": [0.9, 0.9, 0.85, 1], "friction": 0.5,
                    "info": {"center": [cx, cup[1], th + ch / 2], "radius_m": cr, "height_m": ch}})
        S["goal"] = {"type": "touch", "effector": "right_hand", "object": "cup", "target_point": [cx, cup[1], th + ch / 2],
                     "tolerance_m": 0.02, "support": "floor"}
        S["description"] = (f"Walk to the table (top {th:.2f} m) and touch the cup with your right hand. The cup "
                            f"stands {inset:.2f} m in from the near table edge. Do not move the cup.")
        S["duration_hint_s"] = 7.0
        S["path"] = [[0, 0], [0, edge]]
    elif name == "S8_jump_down":
        h = _j(rng, seed, 0.6, 0.08)
        boxes = [([0.0, 0.0, h / 2], [0.8, 0.8, h])]
        obj.append({"name": "jump_box", "kind": "boxes", "boxes": boxes, "static": True, "role": "platform",
                    "color": [0.35, 0.45, 0.35, 1], "friction": 0.8,
                    "info": {"top_height_m": h, "front_edge_y": -0.4}})
        S["start"] = {"position": [0.0, 0.0, h], "heading_rad": 0.0}
        S["goal"] = {"type": "jump_down", "from_object": "jump_box", "position": [0.0, -0.9, 0.0],
                     "tolerance_m": 0.25, "support": "floor"}
        S["description"] = (f"You stand on a {h:.2f} m high box. Jump down to land on the floor 0.5 m beyond the "
                            "box's front edge (the goal mark) and stand.")
        S["duration_hint_s"] = 4.0
        S["path"] = [[0, 0], [0, -0.9]]
    elif name == "S9_push_crate":
        m = 40.0 if seed == 0 else float(40.0 + rng.uniform(-10, 10))
        mu = 0.4
        s = 0.6
        cy = -1.5
        obj.append({"name": "crate", "kind": "boxes", "boxes": [([0.0, cy, s / 2], [s, s, s])], "static": False,
                    "role": "prop", "mass_kg": m, "friction": mu, "color": [0.6, 0.45, 0.2, 1],
                    "info": {"size_m": [s, s, s], "friction_vs_floor": mu,
                             "sliding_force_N": round(mu * m * 9.81, 1)}})
        S["goal"] = {"type": "push", "object": "crate", "displacement": [0.0, -1.0, 0.0], "tolerance_m": 0.1,
                     "support": "floor"}
        S["description"] = (f"Walk to the {m:.0f} kg crate (friction coefficient {mu} against the floor) and push it "
                            "1.0 m straight ahead with both hands.")
        S["duration_hint_s"] = 8.0
        S["path"] = [[0, 0], [0, cy - 1.0]]
    elif name == "S11_carry_box":
        sh = 0.6
        th = _j(rng, seed, 0.75, 0.04)
        obj.append({"name": "stand", "kind": "boxes", "boxes": [([0.0, -1.0, sh / 2], [0.5, 0.5, sh])], "static": True,
                    "role": "furniture", "color": [0.4, 0.4, 0.45, 1], "friction": 0.5, "info": {"top_height_m": sh}})
        tw, td, tt = 1.0, 0.8, 0.04
        ty = -5.0
        boxes = [([0.0, ty, th - tt / 2], [tw, td, tt])]
        for sx in (-1, 1):
            for sy in (-1, 1):
                boxes.append(([sx * (tw / 2 - 0.05), ty + sy * (td / 2 - 0.05), (th - tt) / 2], [0.05, 0.05, th - tt]))
        obj.append({"name": "table", "kind": "boxes", "boxes": boxes, "static": True, "role": "table",
                    "color": [0.55, 0.4, 0.28, 1], "friction": 0.5,
                    "info": {"top_height_m": th, "center": [0.0, ty, th], "size_m": [tw, td]}})
        bs = 0.4
        obj.append({"name": "carry_box", "kind": "boxes", "boxes": [([0.0, -1.0, sh + bs / 2], [bs, bs, bs])],
                    "static": False, "role": "prop", "mass_kg": 10.0, "friction": 0.5, "color": [0.75, 0.6, 0.3, 1],
                    "info": {"size_m": [bs, bs, bs]}})
        S["goal"] = {"type": "carry", "object": "carry_box", "place_on": "table", "place_point": [0.0, ty, th],
                     "tolerance_m": 0.15, "support": "floor"}
        S["description"] = ("Pick up the 10 kg box (0.4 m cube) from the stand in front of you with both hands, carry "
                            f"it to the table 4 m further on (top {th:.2f} m) and put it down on the table centre.")
        S["duration_hint_s"] = 12.0
        S["path"] = [[0, 0], [0, ty]]
    elif name.startswith("S12_jump_up"):
        h = _j(rng, seed, 0.4, 0.05)
        boxes = [([0.0, -1.0, h / 2], [0.8, 0.8, h])]
        obj.append({"name": "jump_box", "kind": "boxes", "boxes": boxes, "static": True, "role": "platform",
                    "color": [0.35, 0.45, 0.35, 1], "friction": 0.8,
                    "info": {"top_height_m": h, "front_edge_y": -0.6}})
        S["goal"] = {"type": "jump_up", "onto": "jump_box", "position": [0.0, -1.0, h], "tolerance_m": 0.3,
                     "support": "jump_box"}
        S["description"] = (f"Jump with both feet onto the {h:.2f} m high box whose front edge is 0.6 m ahead of you "
                            "and stand on it." + (" The scene is on the Moon (gravity 1.62 m/s^2)." if g < 5 else ""))
        S["duration_hint_s"] = 4.0
        S["path"] = [[0, 0], [0, -1.0]]
    else:
        raise KeyError(name)
    return S
