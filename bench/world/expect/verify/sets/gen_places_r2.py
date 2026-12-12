"""Round-2 worlds for the expect verification: fresh seeds, two new themes (hotel, library) and
a naming / axis / key convention the builder has not seen in round 1.

Styles (same seed -> same geometry and defects in both):
  r1conv  round-1 conventions (Blender-like names, Z up, `rated_load_kg`), new seeds and themes
  fresh   SketchUp-like names (`Chair#4`), side as a prefix (`LeftLamp`, `RightLamp`), door
          leaves named `Leaf#n`, floors `Slab`, walls `Partition#n`, ceilings `Soffit`,
          a planted duplicate gets the next free number (nothing in its name says "copy"),
          load limits under `weight_limit_kg`, and the world is Y-up (gravity -Y).

usage: gen_places_r2.py OUTDIR   -> OUTDIR/<style>/<world>.json + .truth.json, OUTDIR/<style>_twins/
"""
import json
import math
import os
import random
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_places as gp  # noqa: E402

THEMES = ["hotel", "library", "clinic", "school", "warehouse", "flat"]
SEEDS = [301, 302]
CLEAN = 399
gp.CLEAN_SEED = CLEAN

gp.ROOMS.update({
    "hotel": ["GuestRoom", "GuestRoom", "GuestRoom", "Lobby", "Linen"],
    "library": ["Stacks", "ReadingRoom", "ReadingRoom", "Workroom"],
})
gp.SITE.update({"hotel": "Hotel", "library": "Library"})
gp.DIMS.update({"GuestRoom": (4.5, 5), "Lobby": (10, 8), "Linen": (5, 4), "Stacks": (10, 8),
                "ReadingRoom": (9, 7), "Workroom": (5, 4)})
gp.THEMES = THEMES  # build() uses THEMES.index for its seed

_furnish1 = gp.furnish


def furnish(w, theme, room, rng, decoy_ok):
    if theme not in ("hotel", "library"):
        _furnish1(w, theme, room, rng, decoy_ok)
    else:
        _furnish2(w, theme, room, rng, decoy_ok)
    decoys2(w, room)


def decoys2(w, room):
    """Round-2 decoy classes (not in round 1): each looks wrong to a peer rule and is right."""
    rp, t = room["path"], room["type"]
    W, D = room["W"], room["D"]
    q = room["q"]
    if t in ("Linen", "Workroom", "Store", "Office", "Racking"):
        # storage above reach with a step ladder standing under it
        w.part(f"{rp}/HighShelf", (-.45, -.2, 0), (.45, .2, .03), gp.RP(room, (W / 2, D - .25, 2.25)), q, "steel", "static", 6.0)
        r = gp.put(w, room, f"{rp}/SpareTote", "Tote", (W / 2, D - .25, 2.28))
        w.part(f"{rp}/StepLadder", (-.25, -.06, 0), (.25, .06, 1.6), gp.RP(room, (W / 2, D - .9, 0)), q, "aluminium", "dynamic", 7.0)
        w.decoys.append({"kind": "r2_high_storage_with_ladder", "paths": [r["path"]]})
    if t in ("Lobby", "LivingRoom", "StaffRoom"):
        # a screen on a wall bracket, above reach by design
        w.part(f"{rp}/WallBracket", (-.3, -.15, 0), (.3, .15, .03), gp.RP(room, (W - .4, D / 2, 2.05)), q, "steel", "static", 3.0)
        w.part(f"{rp}/BracketArm", (-.03, -.03, -.3), (.03, .03, 0), gp.RP(room, (W - .4, D / 2, 2.05)), q, "steel", "static", 1.0)
        r = gp.put(w, room, f"{rp}/WallScreen", "Monitor", (W - .4, D / 2, 2.08), math.pi / 2)
        w.decoys.append({"kind": "r2_screen_on_wall_bracket", "paths": [r["path"]]})
    if t in ("Lobby", "Corridor", "WaitingRoom", "Bay"):
        # a row along the door wall that leaves the doorway free
        pitch = 0.9
        n = int((W - 1.0) / pitch)
        nm = gp.Namer()
        rowp = f"{rp}/DoorWallRow"
        w.group(rowp)
        gap = None
        for i in range(n):
            x = .6 + pitch * i
            if abs(x - W / 2) < .6:
                gap = gap or i
                continue
            r = gp.put(w, room, f"{rowp}/{nm('Bin')}", "Bin", (x, .4, 0))
            r["row"] = rowp
            r["decoy_row"] = True
        w.decoys.append({"kind": "r2_row_gap_at_doorway", "paths": [p for p in w.objs if p.startswith(rowp + "/")], "cont": rowp})
    if t in ("LivingRoom", "GuestRoom"):
        # a rolled rug lying on the floor (a roll lies down), no holder
        (dx, dy, dz) = (.25, .25, 1.6)
        qq = gp.qmul(q, gp.qaxis((0, 1, 0), math.pi / 2))
        c = gp.RP(room, (W / 2 - .8, D / 2, .125))
        w.part(f"{rp}/RolledRug", (-dx / 2, -dy / 2, 0), (dx / 2, dy / 2, dz), gp.add(c, gp.qrot(qq, (0, 0, -dz / 2))), qq,
               "wool", "dynamic", 9.0, shape="cylinder")
        w.decoys.append({"kind": "r2_rolled_rug_lying", "paths": [f"{rp}/RolledRug"]})


def _furnish2(w, theme, room, rng, decoy_ok):
    rp, t = room["path"], room["type"]
    W, D = room["W"], room["D"]
    nm = gp.Namer()
    put = gp.put
    if t == "GuestRoom":
        bs = f"{rp}/BedSet"
        w.group(bs)
        put(w, room, f"{bs}/Bed", "Bed", (W / 2, D - 1.1, 0))
        for side, sx in (("L", -1), ("R", 1)):
            sfx = f"_{side.lower()}" if w.ann() else f".{side}"
            put(w, room, f"{bs}/NightStand{sfx}", "NightStand", (W / 2 + sx * .75, D - .35, 0))
            put(w, room, f"{bs}/Lamp{sfx}", "Lamp", (W / 2 + sx * .75, D - .35, .55))
        put(w, room, f"{rp}/Wardrobe", "Wardrobe", (.45, 1.6, 0), math.pi / 2)
        ds = f"{rp}/DeskSet"
        w.group(ds)
        put(w, room, f"{ds}/Desk", "Desk", (W - .8, 1.6, 0), math.pi / 2)
        put(w, room, f"{ds}/Chair", "Chair", (W - 1.35, 1.6, 0), math.pi / 2)
        put(w, room, f"{rp}/TVUnit", "TVUnit", (W / 2, .9, 0))
        put(w, room, f"{rp}/TV", "TV", (W / 2, .9, .5))
        put(w, room, f"{rp}/Suitcase", "Tote", (1.3, .7, 0))
    elif t == "Lobby":
        for k, cx in enumerate((2.5, 7.5)):
            cl = f"{rp}/Lounge.{k + 1:03d}"
            w.group(cl)
            put(w, room, f"{cl}/Table", "Table", (cx, D / 2, 0))
            put(w, room, f"{cl}/Sofa.001", "Sofa", (cx, D / 2 + 1.3, 0))
            put(w, room, f"{cl}/Sofa.002", "Sofa", (cx, D / 2 - 1.3, 0), math.pi)
        gp.row_of(w, room, f"{rp}/Planters", "PlantPot", (1.0, D - .5, 0), (1.0, 0, 0), 8)
        put(w, room, f"{rp}/{nm('Bench')}", "Bench", (W / 2, .8, 0))
        put(w, room, f"{rp}/{nm('Bin')}", "Bin", (.5, .5, 0))
    elif t == "Linen":
        gp.shelf_unit(w, room, f"{rp}/{nm('Shelving')}", (1.2, D - .5), [.3, .8, 1.3], "Tote", 2, 50.0)
        gp.row_of(w, room, f"{rp}/Cartons", "Carton", (W - 2.6, 1.0, 0), (.5, 0, 0), 5)
        put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (W - .6, D - .4, 0))
    elif t == "Stacks":
        for k in range(max(1, int((W - 1) / 2.2))):
            gp.shelf_unit(w, room, f"{rp}/Bay.{k + 1:03d}", (1.2 + 2.2 * k, D / 2), [.05, .45, .85, 1.25, 1.65], "Book", 12, None)
        put(w, room, f"{rp}/{nm('Bin')}", "Bin", (.5, .5, 0))
    elif t == "ReadingRoom":
        cols, rows = max(2, int((W - 2) / 1.8)), max(2, int((D - 2) / 1.7))
        for r_ in range(rows):
            rowp = f"{rp}/Row.{r_ + 1:03d}"
            w.group(rowp)
            for c_ in range(cols):
                x, y = 1.3 + 1.8 * c_, 1.4 + 1.7 * r_
                sp = f"{rowp}/Carrel.{c_ + 1:03d}"
                w.group(sp)
                put(w, room, f"{sp}/Desk", "Desk", (x, y, 0), math.pi)
                put(w, room, f"{sp}/Chair", "Chair", (x, y - .55, 0), math.pi)
                put(w, room, f"{sp}/Lamp", "Lamp", (x + .4, y + .15, .75))
    elif t == "Workroom":
        put(w, room, f"{rp}/Table", "Table", (W / 2, D / 2, 0))
        put(w, room, f"{rp}/{nm('Chair')}", "Chair", (W / 2, D / 2 - .75, 0))
        put(w, room, f"{rp}/{nm('Chair')}", "Chair", (W / 2, D / 2 + .75, 0), math.pi)
        put(w, room, f"{rp}/Kettle", "Kettle", (W / 2, D / 2, .75))
        put(w, room, f"{rp}/{nm('Cabinet')}", "Cabinet", (W - .6, D - .4, 0))
        gp.shelf_unit(w, room, f"{rp}/Shelving", (1.2, D - .5), [.3, .8], "Tote", 2, 40.0)


gp.furnish = furnish


# ----------------------------------------------------------------------------- conventions
def seg_fresh(seg, dupmap):
    if seg in dupmap:
        return dupmap[seg]
    m = re.match(r"^(.*)\.(L|R)$", seg)
    if m:
        return ("Left" if m.group(2) == "L" else "Right") + seg_fresh(m.group(1), dupmap)
    m = re.match(r"^Door\.(\d{3})$", seg)
    if m:
        return f"Leaf#{int(m.group(1))}"
    m = re.match(r"^Wall\.(\d{3})$", seg)
    if m:
        return f"Partition#{int(m.group(1))}"
    if seg == "Floor":
        return "Slab"
    if seg == "Ceiling":
        return "Soffit"
    m = re.match(r"^(.*)\.(\d{3})$", seg)
    if m:
        return f"{m.group(1)}#{int(m.group(2))}"
    return seg


def fresh_path(p, dupmap):
    return "/".join(seg_fresh(s, dupmap) for s in p.split("/"))


def to_fresh(world, truth, twin):
    # duplicates planted as `X.004.001` get the next free number of their stem
    dupmap = {}
    names = {}
    for n in world["nodes"]:
        last = n["path"].rsplit("/", 1)[-1]
        m = re.match(r"^(.*)\.(\d{3})$", last)
        if m:
            names[m.group(1)] = max(names.get(m.group(1), 0), int(m.group(2)))
    for n in world["nodes"]:
        last = n["path"].rsplit("/", 1)[-1]
        m = re.match(r"^(.*)\.(\d{3})\.001$", last)
        if m and last not in dupmap:
            stem = m.group(1)
            names[stem] = names.get(stem, 0) + 1
            dupmap[last] = f"{stem}#{names[stem]}"
    qx = gp.qaxis((1.0, 0.0, 0.0), -math.pi / 2)  # Z-up -> Y-up: (x, y, z) -> (x, z, -y)

    def conv(doc):
        for n in doc["nodes"]:
            n["path"] = fresh_path(n["path"], dupmap)
            if n["kind"] == "part":
                x, y, z = n["position"]
                n["position"] = [x, z, -y]
                n["rotation_xyzw"] = list(gp.qmul(qx, tuple(n.get("rotation_xyzw", gp.ID))))
            pr = n.get("props")
            if pr and "rated_load_kg" in pr:
                pr["weight_limit_kg"] = pr.pop("rated_load_kg")
        doc["gravity"] = [0, -9.80665, 0]
        return doc
    conv(world)
    if twin:
        conv(twin)
    for d in truth["defects"]:
        d["subject"] = fresh_path(d["subject"], dupmap)
        d["paths"] = sorted({fresh_path(p, dupmap) for p in d["paths"]})
        for k in ("removed",):
            if k in d:
                d[k] = [fresh_path(p, dupmap) for p in d[k]]
    for dc in truth["decoys"]:
        dc["paths"] = [fresh_path(p, dupmap) for p in dc["paths"]]
        if dc.get("cont"):
            dc["cont"] = fresh_path(dc["cont"], dupmap)
    truth["style"] = "fresh"
    return world, truth, twin


def main():
    out = sys.argv[1]
    for style in ("r1conv", "fresh"):
        os.makedirs(os.path.join(out, style), exist_ok=True)
        os.makedirs(os.path.join(out, style + "_twins"), exist_ok=True)
        for theme in THEMES:
            for size in gp.SIZES:
                for seed in SEEDS + [CLEAN]:
                    world, truth, twin = gp.make(theme, size, seed, "bare")
                    truth["style"] = style
                    if style == "fresh":
                        world, truth, twin = to_fresh(world, truth, twin)
                    b = os.path.join(out, style, world["title"])
                    json.dump(world, open(b + ".json", "w"), separators=(",", ":"))
                    json.dump(truth, open(b + ".truth.json", "w"), indent=1)
                    if seed != CLEAN:
                        json.dump(twin, open(os.path.join(out, style + "_twins", world["title"] + ".clean.json"), "w"),
                                  separators=(",", ":"))
                    print(style, world["title"], truth["things"], len(truth["defects"]), len(truth["decoys"]), flush=True)


if __name__ == "__main__":
    random.seed(0)
    main()
