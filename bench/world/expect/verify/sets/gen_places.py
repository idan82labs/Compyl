"""Independent world generator for verifying the `expect` set queries (outliers / loads / entry).

Written by the verifier, not by the engine's builder, without reading the engine's generators.
Places unlike an office or a workshop: clinic, school (classroom block), warehouse, flat.
Own naming (Blender-like `Name.001`, `.L` / `.R`, capitalised `Door.001`), own hierarchy
(site / wing / level / room / set / object / part), almost no properties.

Two annotation styles of the SAME world (same seed, same geometry, same defects):
  bare       room type only in the room's name; load limits under `rated_load_kg`; no
             `category`, no `room_type`, no notes, no reach rule beyond the world rule.
  annotated  the development split author's keys added: `room_type`, `capacity_kg`,
             `category: structure`, doors named `door_N`, mirror suffixes `_l` / `_r`.

usage: gen_places.py OUTDIR      writes OUTDIR/<style>/<world>.json and <world>.truth.json
"""
import json
import math
import os
import random
import sys

THEMES = ["clinic", "school", "warehouse", "flat"]
SIZES = [100, 1000, 10000]
SEEDS = [101, 102]          # defective worlds; seed 199 = fully clean
CLEAN_SEED = 199
LEVELS = ["blatant", "clear", "marginal"]


# ----------------------------------------------------------------------------- math
def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def qaxis(axis, ang):
    s = math.sin(ang / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(ang / 2))


def qrot(q, v):
    x, y, z, w = q
    # v' = q v q*
    p = (v[0], v[1], v[2], 0.0)
    r = qmul(qmul(q, p), (-x, -y, -z, w))
    return (r[0], r[1], r[2])


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


ID = (0.0, 0.0, 0.0, 1.0)
ZAX = (0.0, 0.0, 1.0)


# ----------------------------------------------------------------------------- world
class World:
    def __init__(self, style, title):
        self.style = style
        self.title = title
        self.nodes = {}          # path -> node dict (insertion ordered)
        self.objs = {}           # object path -> record
        self.rooms = {}          # room path -> record
        self.decoys = []
        self.defects = []

    def ann(self):
        return self.style == "annotated"

    def place(self, path, props=None):
        n = {"path": path, "kind": "place"}
        if props:
            n["props"] = props
        self.nodes[path] = n

    def group(self, path):
        self.nodes[path] = {"path": path, "kind": "group"}

    def part(self, path, lo, hi, pos, rot=ID, mat="wood", role="dynamic", mass=1.0,
             props=None, shape=None):
        n = {"path": path, "kind": "part", "box_min": list(lo), "box_max": list(hi),
             "position": list(pos), "material": mat, "role": role, "mass_kg": round(mass, 6)}
        if rot != ID:
            n["rotation_xyzw"] = list(rot)
        if shape:
            n["shape"] = shape
        if props:
            n["props"] = props
        self.nodes[path] = n
        return n

    # world AABB of one part
    def aabb(self, path):
        n = self.nodes[path]
        q = tuple(n.get("rotation_xyzw", ID))
        lo, hi, p = n["box_min"], n["box_max"], n["position"]
        pts = []
        for x in (lo[0], hi[0]):
            for y in (lo[1], hi[1]):
                for z in (lo[2], hi[2]):
                    pts.append(add(qrot(q, (x, y, z)), p))
        return ([min(c[i] for c in pts) for i in range(3)], [max(c[i] for c in pts) for i in range(3)])

    def obj_aabb(self, rec):
        bs = [self.aabb(p) for p in rec["parts"]]
        return ([min(b[0][i] for b in bs) for i in range(3)], [max(b[1][i] for b in bs) for i in range(3)])

    def export(self):
        return {"schema": "forma.graph-export/1", "title": self.title, "units": "m, kg",
                "gravity": [0, 0, -9.80665],
                "rules": {"reach_m": 2.0, "door_clear_m": 0.9, "contact_tol_m": 0.002,
                          "penetration_tol_m": 0.001},
                "nodes": list(self.nodes.values())}


# Object templates: list of (name, lo, hi, local_pos, material, mass, shape). Local origin is
# the object's bottom centre; front is local -Y (Blender convention).
def leg4(w, d, h, t=0.03, mat="steel", m=0.5, prefix="Leg"):
    out = []
    k = 1
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append((f"{prefix}.{k:03d}", (-t / 2, -t / 2, 0), (t / 2, t / 2, h),
                        (sx * (w / 2 - t), sy * (d / 2 - t), 0), mat, m, None))
            k += 1
    return out


T = {
    "Chair": [("Seat", (-.22, -.21, 0), (.22, .21, .04), (0, 0, .43), "beech", 2.0, None),
              ("Back", (-.22, -.015, 0), (.22, .015, .45), (0, .195, .47), "beech", 1.5, None)]
             + leg4(.44, .42, .43, m=.5),
    "Desk": [("Top", (-.6, -.3, 0), (.6, .3, .03), (0, 0, .72), "laminate", 9.0, None)] + leg4(1.2, .6, .72, m=1.2),
    "Table": [("Top", (-.6, -.45, 0), (.6, .45, .04), (0, 0, .71), "oak", 18.0, None)] + leg4(1.2, .9, .71, t=.05, mat="oak", m=2.0),
    "Bed": [("Frame", (-.45, -1.0, 0), (.45, 1.0, .35), (0, 0, 0), "steel", 45.0, None),
            ("Mattress", (-.43, -.98, 0), (.43, .98, .15), (0, 0, .35), "foam", 12.0, None),
            ("Headboard", (-.45, -.02, 0), (.45, .02, .6), (0, 1.0 - .02, .35), "steel", 8.0, None)],
    "ExamCouch": [("Base", (-.35, -.9, 0), (.35, .9, .6), (0, 0, 0), "steel", 55.0, None),
                  ("Pad", (-.35, -.9, 0), (.35, .9, .1), (0, 0, .6), "vinyl", 6.0, None)],
    "Sofa": [("Base", (-.8, -.45, 0), (.8, .45, .42), (0, 0, 0), "fabric", 30.0, None),
             ("Back", (-.8, -.1, 0), (.8, .1, .45), (0, .35, .42), "fabric", 10.0, None),
             ("Arm.L", (-.1, -.35, 0), (.1, .35, .2), (-.7, -.1, .42), "fabric", 3.0, None),
             ("Arm.R", (-.1, -.35, 0), (.1, .35, .2), (.7, -.1, .42), "fabric", 3.0, None)],
    "Armchair": [("Base", (-.4, -.4, 0), (.4, .4, .42), (0, 0, 0), "fabric", 15.0, None),
                 ("Back", (-.4, -.08, 0), (.4, .08, .45), (0, .32, .42), "fabric", 5.0, None)],
}
SINGLE = {  # name: (dims, material, mass, shape)
    "Cabinet": ((.8, .45, .9), "steel", 38.0, None),
    "Wardrobe": ((1.0, .6, 1.95), "pine", 70.0, None),
    "Fridge": ((.6, .65, 1.8), "steel", 65.0, None),
    "Carton": ((.4, .3, .3), "cardboard", 12.0, None),
    "Book": ((.03, .2, .26), "paper", 0.7, None),
    "Locker": ((.4, .5, 1.8), "steel", 32.0, None),
    "PalletLoad": ((1.2, .8, 1.2), "mixed goods", 420.0, None),
    "GasCylinder": ((.23, .23, 1.4), "steel", 60.0, "cylinder"),
    "PlantPot": ((.35, .35, .5), "terracotta", 9.0, "cylinder"),
    "Lamp": ((.2, .2, .45), "brass", 2.2, "cylinder"),
    "NightStand": ((.45, .4, .55), "pine", 12.0, None),
    "Speaker": ((.2, .2, .3), "plastic", 3.5, None),
    "TV": ((1.2, .06, .7), "glass", 14.0, None),
    "TVUnit": ((1.6, .4, .5), "oak", 30.0, None),
    "Kettle": ((.2, .15, .25), "steel", 1.2, None),
    "Monitor": ((.55, .05, .35), "plastic", 4.0, None),
    "Bin": ((.3, .3, .45), "plastic", 1.5, "cylinder"),
    "Projector": ((.35, .3, .12), "plastic", 3.2, None),
    "Bench": ((2.4, .4, .45), "oak", 25.0, None),
    "SupplyBox": ((.3, .2, .15), "cardboard", 1.5, None),
    "Tote": ((.6, .4, .3), "plastic", 6.0, None),
}


def make_obj(w, path, name, pivot, yaw=0.0, role="dynamic", mass_k=1.0):
    """Places an object (template) or a single part at `pivot` (its bottom centre)."""
    q = qaxis(ZAX, yaw)
    parts = []
    if name in T:
        w.group(path)
        for pn, lo, hi, lp, mat, m, sh in T[name]:
            pos = add(qrot(q, lp), pivot)
            pp = f"{path}/{pn}"
            w.part(pp, lo, hi, pos, q, mat, role, m * mass_k, shape=sh)
            parts.append(pp)
    else:
        (dx, dy, dz), mat, m, sh = SINGLE[name]
        w.part(path, (-dx / 2, -dy / 2, 0), (dx / 2, dy / 2, dz), pivot, q, mat, role, m * mass_k, shape=sh)
        parts.append(path)
    rec = {"path": path, "kind": name, "parts": parts, "pivot": pivot, "yaw": yaw, "role": role}
    w.objs[path] = rec
    return rec


# ----------------------------------------------------------------------------- rooms
class Namer:
    def __init__(self):
        self.c = {}

    def __call__(self, stem):
        self.c[stem] = self.c.get(stem, 0) + 1
        return f"{stem}.{self.c[stem]:03d}"


def room_shell(w, rp, rtype, x0, y0, W, D, wing_q, wing_o, door_ix):
    """Floor, four walls with a door opening on the -Y side, a door leaf and a ceiling.
    Coordinates are wing-local and mapped through (wing_q, wing_o)."""
    def P(p):
        return add(qrot(wing_q, p), wing_o)
    st = {"category": "structure"} if w.ann() else None
    w.part(f"{rp}/Floor", (0, 0, 0), (W, D, .2), P((x0, y0, -.2)), wing_q, "concrete", "static", W * D * .2 * 2300, st)
    h, t = 2.8, .12
    dw, dh = .9, 2.1
    dx = W / 2 - dw / 2
    walls = [((0, 0, 0), (dx, t, h), (x0, y0, 0)),
             ((0, 0, 0), (W - dx - dw, t, h), (x0 + dx + dw, y0, 0)),
             ((0, 0, 0), (dw, t, h - dh), (x0 + dx, y0, dh)),
             ((0, 0, 0), (W, t, h), (x0, y0 + D - t, 0)),
             ((0, 0, 0), (t, D - 2 * t, h), (x0, y0 + t, 0)),
             ((0, 0, 0), (t, D - 2 * t, h), (x0 + W - t, y0 + t, 0))]
    wn = Namer()
    for lo, hi, p in walls:
        vol = hi[0] * hi[1] * hi[2]
        w.part(f"{rp}/{wn('Wall')}", lo, hi, P(p), wing_q, "plaster", "static", vol * 900, st)
    dname = f"door_{door_ix}" if w.ann() else f"Door.{door_ix:03d}"
    w.part(f"{rp}/{dname}", (-dw / 2, -.02, 0), (dw / 2, .02, dh), P((x0 + W / 2, y0 + t / 2, 0)), wing_q,
           "painted wood", "static", 30.0, st)
    w.part(f"{rp}/Ceiling", (0, 0, 0), (W, D, .15), P((x0, y0, h)), wing_q, "gypsum", "static", W * D * .15 * 900, st)
    rec = {"path": rp, "type": rtype, "x0": x0, "y0": y0, "W": W, "D": D, "q": wing_q, "o": wing_o,
           "door": f"{rp}/{dname}", "objs": []}
    w.rooms[rp] = rec
    return rec


def RP(room, p):
    """Room-local point (relative to the room's corner) to world."""
    return add(qrot(room["q"], (room["x0"] + p[0], room["y0"] + p[1], p[2])), room["o"])


def put(w, room, path, name, lp, yaw=0.0, **kw):
    yaw_w = yaw + 2 * math.atan2(room["q"][2], room["q"][3])
    rec = make_obj(w, path, name, RP(room, lp), yaw_w, **kw)
    rec["room"] = room["path"]
    room["objs"].append(rec["path"])
    return rec


def row_of(w, room, parent, name, start, step, n, yaw=0.0, nm=None):
    nm = nm or Namer()
    w.group(parent)
    recs = []
    for i in range(n):
        p = (start[0] + step[0] * i, start[1] + step[1] * i, start[2])
        r = put(w, room, f"{parent}/{nm(name)}", name, p, yaw)
        r["row"] = parent
        recs.append(r)
    return recs


def shelf_unit(w, room, sp, lp, levels, item, per, limit, yaw=0.0):
    """Static shelving: posts + boards; `per` items on each board. Returns board records."""
    w.group(sp)
    W, Dp = 1.5, .5
    boards = []
    qy = qaxis(ZAX, yaw + 2 * math.atan2(room["q"][2], room["q"][3]))
    for k, z in enumerate(levels):
        bp = f"{sp}/Board.{k + 1:03d}"
        props = None
        if limit:
            props = {"capacity_kg": limit} if w.ann() else {"rated_load_kg": limit}
        w.part(bp, (-W / 2, -Dp / 2, 0), (W / 2, Dp / 2, .03), RP(room, (lp[0], lp[1], z)), qy,
               "steel", "static", 14.0, props)
        boards.append({"path": bp, "z": z + .03, "limit": limit, "items": []})
    for k, sx in enumerate((-1, 1)):
        for j, sy in enumerate((-1, 1)):
            w.part(f"{sp}/Post.{2 * k + j + 1:03d}", (-.02, -.02, 0), (.02, .02, levels[-1] + .03),
                   RP(room, (lp[0] + sx * (W / 2 + .02), lp[1] + sy * (Dp / 2 - .02), 0)), qy, "steel", "static", 4.0)
    for b in boards:
        nm = Namer()
        grp = b["path"].replace("Board", "Items")
        w.group(grp)
        pitch = (W - .1) / per
        for i in range(per):
            x = lp[0] - W / 2 + .05 + pitch * (i + .5)
            r = put(w, room, f"{grp}/{nm(item)}", item, (x, lp[1], b["z"]), yaw)
            r["row"] = grp
            r["board"] = b["path"]
            b["items"].append(r["path"])
    return boards


# ----------------------------------------------------------------------------- furnish
def furnish(w, theme, room, rng, decoy_ok):
    rp, t = room["path"], room["type"]
    W, D = room["W"], room["D"]
    nm = Namer()
    if theme == "clinic":
        if t == "WaitingRoom":
            row_of(w, room, f"{rp}/Seating", "Chair", (1.2, D - 1.0, 0), (0.6, 0, 0), max(4, int((W - 2) / .6)), math.pi)
            put(w, room, f"{rp}/{nm('Table')}", "Table", (W / 2, D / 2, 0))
            put(w, room, f"{rp}/{nm('PlantPot')}", "PlantPot", (W - .5, .8, 0))
            put(w, room, f"{rp}/{nm('Bin')}", "Bin", (.5, .8, 0))
            if decoy_ok and rng.random() < .5:
                r = put(w, room, f"{rp}/{nm('Bench')}", "Bench", (W / 2, 1.2, 0))
                w.decoys.append({"kind": "long_but_fits_door", "paths": [r["path"]]})
        elif t == "ExamRoom":
            put(w, room, f"{rp}/{nm('ExamCouch')}", "ExamCouch", (1.0, D / 2, 0))
            ds = f"{rp}/DeskSet"
            w.group(ds)
            put(w, room, f"{ds}/Desk", "Desk", (W - 1.2, D - 1.0, 0), math.pi)
            put(w, room, f"{ds}/Chair", "Chair", (W - 1.2, D - 1.75, 0), math.pi)
            put(w, room, f"{ds}/Monitor", "Monitor", (W - 1.2, D - .8, .75))
            put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (W - .6, 1.0, 0))
            put(w, room, f"{rp}/{nm('Bin')}", "Bin", (W - 1.3, .6, 0))
            w.group(f"{rp}/Supplies")
            for k in range(3):
                put(w, room, f"{rp}/Supplies/{nm('SupplyBox')}", "SupplyBox", (W - .85 + .3 * k, 1.0, .9))
        elif t == "Ward":
            n = max(4, int((W - 1) / 1.4))
            row_of(w, room, f"{rp}/Beds", "Bed", (1.0, D - 1.2, 0), (1.4, 0, 0), n)
            row_of(w, room, f"{rp}/Lockers", "Locker", (1.6, D - .4, 0), (1.4, 0, 0), n - 1, math.pi)
        elif t == "Store":
            shelf_unit(w, room, f"{rp}/{nm('Shelving')}", (1.2, D - .5), [.3, .8, 1.3, 1.8], "Tote", 2, 60.0)
            cyl = row_of(w, room, f"{rp}/Cylinders", "GasCylinder", (W - 2.2, 1.0, 0), (.35, 0, 0), 5)
            if decoy_ok:
                # A cylinder lying in a cradle (designed horizontal).
                cr = f"{rp}/Cradle"
                w.group(cr)
                w.part(f"{cr}/Frame", (-.8, -.2, 0), (.8, .2, .12), RP(room, (W - 1.4, 2.0, 0)), room["q"], "steel", "static", 20.0)
                q = qmul(room["q"], qaxis((0, 1, 0), math.pi / 2))
                (dx, dy, dz), mat, m, sh = SINGLE["GasCylinder"]
                c = RP(room, (W - 1.4 - .7, 2.0, .12 + .115))
                w.part(f"{cr}/GasCylinder", (-dx / 2, -dy / 2, 0), (dx / 2, dy / 2, dz), c, q, mat, "dynamic", m, shape=sh)
                w.decoys.append({"kind": "cylinder_in_cradle", "paths": [f"{cr}/GasCylinder", cr]})
    elif theme == "school":
        if t == "Classroom":
            cols, rows = max(2, int((W - 2) / 1.6)), max(2, int((D - 3) / 1.5))
            up = decoy_ok and rng.random() < .25
            for r_ in range(rows):
                rowp = f"{rp}/Row.{r_ + 1:03d}"
                w.group(rowp)
                for c_ in range(cols):
                    x, y = 1.3 + 1.6 * c_, 1.2 + 1.5 * r_
                    sp = f"{rowp}/Place.{c_ + 1:03d}"
                    w.group(sp)
                    put(w, room, f"{sp}/Desk", "Desk", (x, y, 0))
                    if up:   # chairs upside down on the desks after class
                        ch = put(w, room, f"{sp}/Chair", "Chair", (x, y, 0))
                        flip(w, ch, math.pi, (1, 0, 0), base_z=RP(room, (0, 0, .75))[2])
                        w.decoys.append({"kind": "chairs_up_on_desks", "paths": [ch["path"]] + ch["parts"]})
                    else:
                        put(w, room, f"{sp}/Chair", "Chair", (x, y - .55, 0))
            fr = f"{rp}/Front"
            w.group(fr)
            w.part(f"{fr}/Whiteboard", (-1.2, -.015, 0), (1.2, .015, 1.2), RP(room, (W / 2, D - .14, .9)), room["q"], "enamel", "static", 25.0)
            for side, sx in (("L", -1), ("R", 1)):
                sfx = f"_{side.lower()}" if w.ann() else f".{side}"
                w.part(f"{fr}/Bracket{sfx}", (-.15, -.15, 0), (.15, .15, .03), RP(room, (W / 2 + sx * 1.6, D - .3, 1.7)), room["q"], "steel", "static", 1.0)
                put(w, room, f"{fr}/Speaker{sfx}", "Speaker", (W / 2 + sx * 1.6, D - .3, 1.73))
            put(w, room, f"{rp}/TeacherDesk", "Desk", (W / 2, D - 1.2, 0))
            if decoy_ok:
                # projector on a ceiling-hung shelf (static), above reach by design
                w.part(f"{rp}/ProjectorMount", (-.25, -.25, 0), (.25, .25, .03), RP(room, (W / 2, D / 2, 2.35)), room["q"], "steel", "static", 3.0)
                w.part(f"{rp}/ProjectorRod", (-.02, -.02, 0), (.02, .02, .42), RP(room, (W / 2, D / 2 + .2, 2.38)), room["q"], "steel", "static", 1.0)
                r = put(w, room, f"{rp}/Projector", "Projector", (W / 2, D / 2, 2.38))
                w.decoys.append({"kind": "projector_on_ceiling_mount", "paths": [r["path"]]})
            shelf_unit(w, room, f"{rp}/Bookcase", (W - 1.0, .5), [.1, .6, 1.1], "Book", 12, None)
        elif t == "Corridor":
            n = max(5, int((W - 1) / .45))
            recs = row_of(w, room, f"{rp}/Lockers", "Locker", (.6, D - .4, 0), (.45, 0, 0), n, math.pi)
            if decoy_ok and n >= 7:
                # a pillar stands where one locker would be
                k = n // 2
                gone = recs[k]
                for p in gone["parts"]:
                    del w.nodes[p]
                del w.objs[gone["path"]]
                room["objs"].remove(gone["path"])
                pp = RP(room, (.6 + .45 * k - .2, D - .6, 0))
                w.part(f"{rp}/Pillar", (0, 0, 0), (.4, .4, 2.8), pp, room["q"], "concrete", "static", 1100.0)
                w.decoys.append({"kind": "pillar_in_row", "paths": [f"{rp}/Pillar", recs[k - 1]["path"], recs[k + 1]["path"]], "cont": f"{rp}/Lockers"})
            put(w, room, f"{rp}/{nm('Bench')}", "Bench", (W / 2, 1.0, 0))
            put(w, room, f"{rp}/{nm('Bin')}", "Bin", (.5, .5, 0))
        elif t == "StaffRoom":
            put(w, room, f"{rp}/Table", "Table", (W / 2, D / 2, 0))
            for k, (dx, dy, yw) in enumerate([(-.45, -.75, 0), (.45, -.75, 0), (-.45, .75, math.pi), (.45, .75, math.pi)]):
                put(w, room, f"{rp}/{nm('Chair')}", "Chair", (W / 2 + dx, D / 2 + dy, 0), yw)
            put(w, room, f"{rp}/Fridge", "Fridge", (.5, D - .5, 0))
            put(w, room, f"{rp}/Kettle", "Kettle", (W / 2, D / 2, .75))
            put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (W - .6, D - .4, 0))
    elif theme == "warehouse":
        if t == "Bay":
            for r_ in range(max(1, int((D - 2) / 3))):
                rows = f"{rp}/Lane.{r_ + 1:03d}"
                recs = row_of(w, room, rows, "PalletLoad", (1.2, 1.4 + 3 * r_, 0), (1.5, 0, 0), max(4, int((W - 1.5) / 1.5)))
                del recs
            if decoy_ok:
                # an empty carton among full ones
                cs = f"{rp}/Cartons"
                row_of(w, room, cs, "Carton", (1.0, D - .5, 0), (.5, 0, 0), 6)
                last = sorted(p for p in w.objs if p.startswith(cs + "/"))[-1]
                w.nodes[last]["mass_kg"] = 0.6
                w.decoys.append({"kind": "empty_carton", "paths": [last]})
        elif t == "Racking":
            for k in range(max(1, int((W - 1) / 2.2))):
                shelf_unit(w, room, f"{rp}/Rack.{k + 1:03d}", (1.2 + 2.2 * k, D - .6), [.15, .75, 1.35], "Carton", 3, 80.0)
        elif t == "Office":
            put(w, room, f"{rp}/Desk", "Desk", (W / 2, D / 2, 0), math.pi)
            put(w, room, f"{rp}/Chair", "Chair", (W / 2, D / 2 - .6, 0), math.pi)
            put(w, room, f"{rp}/Monitor", "Monitor", (W / 2, D / 2 + .2, .75))
            put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (.6, D - .4, 0))
            put(w, room, f"{rp}/Kettle", "Kettle", (W - .5, D - .4, .9))
    elif theme == "flat":
        if t == "LivingRoom":
            put(w, room, f"{rp}/Sofa", "Sofa", (W / 2, D - .8, 0))
            put(w, room, f"{rp}/CoffeeTable", "Table", (W / 2, D / 2, 0))
            put(w, room, f"{rp}/TVUnit", "TVUnit", (W / 2, .5, 0))
            put(w, room, f"{rp}/TV", "TV", (W / 2, .5, .5))
            put(w, room, f"{rp}/{nm('Armchair')}", "Armchair", (.9, D / 2, 0), -math.pi / 2)
            put(w, room, f"{rp}/{nm('Armchair')}", "Armchair", (W - .9, D / 2, 0), math.pi / 2)
            shelf_unit(w, room, f"{rp}/Bookshelf", (.9, .4), [.05, .45, .85, 1.25], "Book", 14, None)
        elif t == "Kitchen":
            put(w, room, f"{rp}/Fridge", "Fridge", (.5, D - .5, 0))
            put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (1.4, D - .4, 0))
            put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (2.25, D - .4, 0))
            put(w, room, f"{rp}/Kettle", "Kettle", (1.4, D - .4, .9))
            dn = f"{rp}/Dining"
            w.group(dn)
            put(w, room, f"{dn}/Table", "Table", (W / 2, D / 2 - .3, 0))
            for k, (dx, dy, yw) in enumerate([(-.45, -.75, 0), (.45, -.75, 0), (-.45, .75, math.pi), (.45, .75, math.pi)]):
                put(w, room, f"{dn}/Chair.{k + 1:03d}", "Chair", (W / 2 + dx, D / 2 - .3 + dy, 0), yw)
        elif t == "Bedroom":
            bs = f"{rp}/BedSet"
            w.group(bs)
            put(w, room, f"{bs}/Bed", "Bed", (W / 2, D - 1.1, 0))
            for side, sx in (("L", -1), ("R", 1)):
                sfx = f"_{side.lower()}" if w.ann() else f".{side}"
                put(w, room, f"{bs}/NightStand{sfx}", "NightStand", (W / 2 + sx * .75, D - .35, 0))
                put(w, room, f"{bs}/Lamp{sfx}", "Lamp", (W / 2 + sx * .75, D - .35, .55))
            put(w, room, f"{rp}/Wardrobe", "Wardrobe", (W - .6, 1.0, 0), math.pi / 2)
            put(w, room, f"{rp}/Suitcase", "Tote", (W - .6, 1.0, 1.95))


def flip(w, rec, ang, axis, base_z=None):
    """Rotates an object about a horizontal axis through its bbox centre, then re-seats its
    bottom at `base_z` (default: its old bottom)."""
    lo, hi = w.obj_aabb(rec)
    c = tuple((lo[i] + hi[i]) / 2 for i in range(3))
    z0 = lo[2] if base_z is None else base_z
    q = qaxis(axis, ang)
    for p in rec["parts"]:
        n = w.nodes[p]
        n["position"] = list(add(qrot(q, sub(n["position"], c)), c))
        n["rotation_xyzw"] = list(qmul(q, tuple(n.get("rotation_xyzw", ID))))
    lo2, _ = w.obj_aabb(rec)
    move(w, rec, (0, 0, z0 - lo2[2]))


def move(w, rec, d):
    for p in rec["parts"]:
        n = w.nodes[p]
        n["position"] = list(add(n["position"], d))


ROOMS = {
    "clinic": ["WaitingRoom", "ExamRoom", "ExamRoom", "Ward", "Store"],
    "school": ["Classroom", "Classroom", "Corridor", "StaffRoom"],
    "warehouse": ["Bay", "Racking", "Bay", "Office"],
    "flat": ["LivingRoom", "Kitchen", "Bedroom", "Bedroom"],
}
SITE = {"clinic": "Clinic", "school": "SchoolBlock", "warehouse": "Depot", "flat": "Housing"}
DIMS = {"WaitingRoom": (7, 5), "ExamRoom": (4, 4), "Ward": (9, 5), "Store": (6, 4), "Classroom": (8, 7),
        "Corridor": (8, 3), "StaffRoom": (5, 4), "Bay": (10, 8), "Racking": (8, 4), "Office": (4, 4),
        "LivingRoom": (6, 5), "Kitchen": (4, 4), "Bedroom": (4, 4)}


def build(theme, size, seed, style):
    rng = random.Random(seed * 1000 + SIZES.index(size) * 10 + THEMES.index(theme))
    w = World(style, f"{theme}_{size}_s{seed}")
    site = SITE[theme]
    w.place(site)
    unit = 0
    wing_ix = 0
    door_ix = 0
    while True:
        wing_ix += 1
        wp = f"{site}/Wing.{wing_ix:03d}"
        w.place(wp)
        # every third wing is rotated (a rotated building)
        yaw = math.radians(25) if wing_ix % 3 == 2 else 0.0
        wq = qaxis(ZAX, yaw)
        wo = (0.0, (wing_ix - 1) * 30.0, 0.0)
        lvp = f"{wp}/Level.1"
        w.place(lvp)
        x = 0.0
        rn = Namer()
        for _ in range(3):  # three units per wing
            unit += 1
            up = f"{lvp}/Unit.{unit:03d}" if theme in ("flat",) else lvp
            if up != lvp:
                w.place(up)
            for rt in ROOMS[theme]:
                Wd, Dd = DIMS[rt]
                rp = f"{up}/{rn(rt)}"
                door_ix += 1
                props = {"room_type": rt_words(rt)} if w.ann() else None
                w.place(rp, props)
                room = room_shell(w, rp, rt, x, 0.0, Wd, Dd, wq, wo, door_ix if w.ann() else 1)
                furnish(w, theme, room, rng, decoy_ok=True)
                x += Wd + 0.5
            n_things = sum(1 for n in w.nodes.values() if n["kind"] == "part")
            if n_things >= size:
                return w, rng


def rt_words(rt):
    out = ""
    for ch in rt:
        out += (" " + ch.lower()) if ch.isupper() and out else ch.lower()
    return out


# ----------------------------------------------------------------------------- defects
def scale_obj(w, rec, k):
    lo, hi = w.obj_aabb(rec)
    base = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])
    for p in rec["parts"]:
        n = w.nodes[p]
        n["box_min"] = [v * k for v in n["box_min"]]
        n["box_max"] = [v * k for v in n["box_max"]]
        n["position"] = list(add(base, tuple(v * k for v in sub(n["position"], base))))


def yaw_obj(w, rec, ang):
    lo, hi = w.obj_aabb(rec)
    c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 0)
    q = qaxis(ZAX, ang)
    for p in rec["parts"]:
        n = w.nodes[p]
        d = sub(n["position"], c)
        n["position"] = list(add(qrot(q, d), c))
        n["rotation_xyzw"] = list(qmul(q, tuple(n.get("rotation_xyzw", ID))))


def obj_paths(rec):
    return sorted(set([rec["path"]] + rec["parts"]))


MAG = {  # level -> parameter
    "wrong_size": {"blatant": 0.001, "clear": 0.01, "marginal": 1.6},
    "mass": {"blatant": 1000.0, "clear": 40.0, "marginal": 6.0},
    "upside_down": {"blatant": 180.0, "clear": 160.0, "marginal": 140.0},
    "on_side": {"blatant": 90.0, "clear": 60.0, "marginal": 35.0},
    "facing_away": {"blatant": 180.0, "clear": 130.0, "marginal": 100.0},
    "out_of_reach": {"blatant": 2.9, "clear": 2.35, "marginal": 2.06},
    "row_gap": {"blatant": 1, "clear": 1, "marginal": 2},          # members removed
    "left_room": {"blatant": 3.0, "clear": 0.8, "marginal": 0.25},  # metres beyond the wall
    "wrong_room_type": {"blatant": 1, "clear": 1, "marginal": 1},
    "mirror": {"blatant": 0.5, "clear": 0.15, "marginal": 0.06},
    "duplicate": {"blatant": 0.0, "clear": 0.0004, "marginal": 0.004},
    "overloaded": {"blatant": 5.0, "clear": 1.5, "marginal": 1.1},
    "too_big_for_door": {"blatant": 1.6, "clear": 1.15, "marginal": 1.03},
}
KINDS = list(MAG)


def candidates(w, kind):
    dec = {p for dc in w.decoys for p in dc["paths"]}
    objs = [r for r in w.objs.values() if all(p in w.nodes for p in r["parts"]) and not r.get("used")
            and not dec.intersection(obj_paths(r))]
    if kind in ("left_room", "wrong_room_type", "too_big_for_door", "out_of_reach"):
        # moving or growing a row member would also open a gap in its row
        objs = [r for r in objs if not r.get("row")]
    if kind in ("mass", "wrong_size", "duplicate"):
        # a heavier thing on a rated board would also overload the board
        objs = [r for r in objs if not r.get("board")]
    dyn = [r for r in objs if r["role"] == "dynamic" and "Cradle" not in r["path"]]
    if kind in ("wrong_size", "mass", "upside_down", "on_side"):
        return [r for r in dyn if r["kind"] in ("Chair", "Carton", "Tote", "Lamp", "Bin", "PlantPot", "Kettle", "Book",
                                                 "GasCylinder", "Monitor", "Locker", "SupplyBox", "NightStand", "Armchair", "Desk")]
    if kind == "facing_away":
        return [r for r in dyn if r["kind"] in ("Chair", "Armchair") or (r["kind"] == "Locker")]
    if kind == "out_of_reach":
        return [r for r in dyn if r["kind"] in ("Kettle", "Tote", "SupplyBox", "Monitor", "Lamp", "PlantPot", "Bin") and not r.get("row")]
    if kind == "row_gap":
        return [r for r in dyn if r.get("row") and sum(1 for o in w.objs.values() if o.get("row") == r["row"] and not o.get("used")) >= 5]
    if kind in ("left_room",):
        return [r for r in dyn if r["kind"] in ("Chair", "Table", "Cabinet", "Bin", "PlantPot", "Bench", "Fridge", "Desk", "Armchair", "PalletLoad")]
    if kind == "wrong_room_type":
        return [r for r in dyn if r["kind"] in ("Fridge", "ExamCouch", "Bed", "Sofa", "Wardrobe", "TVUnit", "PalletLoad", "Locker", "Cabinet")]
    if kind == "mirror":
        return [r for r in dyn if r["path"].endswith(("_r", ".R")) and r["kind"] in ("Speaker", "Lamp", "NightStand")]
    if kind == "duplicate":
        return [r for r in dyn if r["kind"] in ("Chair", "Carton", "Tote", "Cabinet", "Bin", "Book", "Kettle", "Desk", "PlantPot")]
    if kind == "overloaded":
        return [r for r in dyn if r.get("board") and w.nodes[r["board"]].get("props")]
    if kind == "too_big_for_door":
        return [r for r in dyn if r["kind"] in ("Wardrobe", "Fridge", "Cabinet", "Locker")]
    return []


def plant(w, rng, kind, level):
    cands = candidates(w, kind)
    if not cands:
        return None
    rec = rng.choice(cands)
    m = MAG[kind][level]
    d = {"kind": kind, "level": level, "subject": rec["path"], "paths": obj_paths(rec), "magnitude": m}
    if kind == "wrong_size":
        scale_obj(w, rec, m)
    elif kind == "mass":
        for p in rec["parts"]:
            w.nodes[p]["mass_kg"] = round(w.nodes[p]["mass_kg"] * m, 6)
    elif kind == "upside_down":
        flip(w, rec, math.radians(m), (1, 0, 0))
    elif kind == "on_side":
        flip(w, rec, math.radians(m), (0, 1, 0))
    elif kind == "facing_away":
        yaw_obj(w, rec, math.radians(m))
    elif kind == "out_of_reach":
        # a fixed wall shelf at height h carries the thing
        room = w.rooms[rec["room"]]
        lo, hi = w.obj_aabb(rec)
        h = m
        floor_top = RP(room, (0, 0, 0))[2]
        sp = rec["path"].rsplit("/", 1)[0] + "/WallShelf.H"
        if sp in w.nodes:
            return None
        cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
        w.part(sp, (-.4, -.2, -.03), (.4, .2, 0), (cx, cy, floor_top + h), room["q"], "steel", "static", 5.0)
        move(w, rec, (0, 0, floor_top + h - lo[2]))
        d["paths"].append(sp)
    elif kind == "row_gap":
        row = [o for o in w.objs.values() if o.get("row") == rec["row"]]
        row.sort(key=lambda o: o["path"])
        k = len(row) // 2
        gone = row[k:k + int(m)]
        for g in gone:
            for p in g["parts"]:
                w.nodes.pop(p, None)
            w.nodes.pop(g["path"], None)
            g["used"] = True
        d["subject"] = rec["row"]
        d["paths"] = sorted(set([rec["row"]] + [p for o in row for p in obj_paths(o)]))
        d["removed"] = [g["path"] for g in gone]
    elif kind == "left_room":
        room = w.rooms[rec["room"]]
        lo, hi = w.obj_aabb(rec)
        # push it out through the back wall (+Y of the room) by m beyond the wall
        back = RP(room, (0, room["D"], 0))
        ydir = qrot(room["q"], (0, 1, 0))
        # distance from the object's centre to the back wall along +Y
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 0)
        dist = (back[0] - c[0]) * ydir[0] + (back[1] - c[1]) * ydir[1]
        s = dist + m
        move(w, rec, (ydir[0] * s, ydir[1] * s, 0))
    elif kind == "wrong_room_type":
        others = [r for r in w.rooms.values() if r["type"] != w.rooms[rec["room"]]["type"]
                  and not any(w.objs[o]["kind"] == rec["kind"] for o in r["objs"] if o in w.objs)]
        if not others:
            return None
        room = rng.choice(others)
        lo, hi = w.obj_aabb(rec)
        # place it at the room centre's free strip near the door side (y = 1.2)
        tgt = RP(room, (room["W"] - 1.0, 1.6, 0))
        move(w, rec, (tgt[0] - (lo[0] + hi[0]) / 2, tgt[1] - (lo[1] + hi[1]) / 2, tgt[2] - lo[2]))
        # re-parent under the new room (rename paths)
        newp = f"{room['path']}/{rec['path'].rsplit('/', 1)[1]}"
        if newp in w.nodes:
            newp += "_x"
        ren = {}
        for p in [rec["path"]] + rec["parts"]:
            ren[p] = newp + p[len(rec["path"]):]
        items = []
        for p, n in list(w.nodes.items()):
            items.append((ren.get(p, p), n))
            if p in ren:
                n["path"] = ren[p]
        w.nodes = dict(items)
        d["from"] = rec["room"]
        d["to"] = room["path"]
        rec["path"], rec["parts"] = newp, [ren[p] for p in rec["parts"]]
        d["subject"] = newp
        d["paths"] = obj_paths(rec)
    elif kind == "mirror":
        if level == "marginal":
            yaw_obj(w, rec, math.radians(25))   # turned 25 deg
            d["magnitude"] = "yaw 25deg"
        else:
            ydir = (1, 0, 0)
            move(w, rec, (ydir[0] * m, 0, 0))
        other = rec["path"][:-2] + ("_l" if rec["path"].endswith("_r") else ".L")
        d["paths"] = sorted(set(d["paths"] + [other]))
    elif kind == "duplicate":
        # Blender-style duplicate name: Chair.004 -> Chair.004.001
        newp = rec["path"] + ".001"
        if rec["path"] in w.nodes and w.nodes[rec["path"]]["kind"] == "group":
            w.group(newp)
        for p in rec["parts"]:
            n = json.loads(json.dumps(w.nodes[p]))
            n["path"] = newp + p[len(rec["path"]):]
            n["position"] = [n["position"][0] + m, n["position"][1], n["position"][2]]
            w.nodes[n["path"]] = n
        d["paths"] = sorted(set(d["paths"] + [newp] + [newp + p[len(rec["path"]):] for p in rec["parts"]]))
    elif kind == "overloaded":
        b = rec["board"]
        lim = w.nodes[b].get("props", {})
        lim = float(lim.get("capacity_kg", lim.get("rated_load_kg", 0)))
        items = [w.objs[i] for i in w.objs if w.objs[i].get("board") == b]
        tot = sum(w.nodes[p]["mass_kg"] for it in items for p in it["parts"])
        k = m * lim / max(tot, 1e-9)
        for it in items:
            for p in it["parts"]:
                w.nodes[p]["mass_kg"] = round(w.nodes[p]["mass_kg"] * k, 6)
            it["used"] = True
        d["subject"] = b
        d["paths"] = sorted(set([b, b.replace("Board", "Items")] + [p for it in items for p in obj_paths(it)]))
    elif kind == "too_big_for_door":
        # grow every dimension of a single-part thing to >= m x the 0.9 m door width: its
        # two smallest dimensions no longer pass a 0.9 x 2.1 m opening.
        n = w.nodes[rec["parts"][0]]
        for i in (0, 1, 2):   # z: box_min is 0, it grows upward
            ext = n["box_max"][i] - n["box_min"][i]
            k = max(1.0, m * 0.9 / ext)
            n["box_min"][i] *= k
            n["box_max"][i] *= k
        room = w.rooms[rec["room"]]
        d["paths"].append(room["door"])
    rec["used"] = True
    return d


def make(theme, size, seed, style):
    w, rng = build(theme, size, seed, style)
    twin = json.loads(json.dumps(w.export()))   # the same world before any defect is planted
    if seed != CLEAN_SEED:
        prng = random.Random(seed * 7 + size)
        reps = {100: 1, 1000: 1, 10000: 2}[size]
        for r in range(reps):
            for i, kind in enumerate(KINDS):
                level = LEVELS[(i + r + seed) % 3]
                d = plant(w, prng, kind, level)
                if d:
                    d["id"] = f"d{len(w.defects) + 1:02d}"
                    w.defects.append(d)
    things = sum(1 for n in w.nodes.values() if n["kind"] == "part")
    truth = {"world": w.title, "style": style, "theme": theme, "size": size, "seed": seed,
             "things": things, "defects": w.defects, "decoys": w.decoys}
    return w.export(), truth, twin


def main():
    out = sys.argv[1]
    for style in ("bare", "annotated"):
        os.makedirs(os.path.join(out, style), exist_ok=True)
        for theme in THEMES:
            for size in SIZES:
                for seed in SEEDS + [CLEAN_SEED]:
                    world, truth, twin = make(theme, size, seed, style)
                    b = os.path.join(out, style, world["title"])
                    json.dump(world, open(b + ".json", "w"), separators=(",", ":"))
                    if seed != CLEAN_SEED:
                        os.makedirs(os.path.join(out, style + "_twins"), exist_ok=True)
                        json.dump(twin, open(os.path.join(out, style + "_twins", world["title"] + ".clean.json"), "w"),
                                  separators=(",", ":"))
                    json.dump(truth, open(b + ".truth.json", "w"), indent=1)
                    print(style, world["title"], truth["things"], len(truth["defects"]), len(truth["decoys"]))


if __name__ == "__main__":
    main()
