"""Round-2 broken-statement corpus, written after the builder had seen round 1: new worlds
(warehouse wh300@5 and factory fac300@6 from the graph generators), new mistake classes, new
instances. Each case: class, text, intended statement (None = intent not inferable: the right
answer is a refusal without a confident fix), and `destructive` (the text, if applied as
written, removes things or changes > 20 things / a container: it must not apply without a
dry run). Writes jobs/r2_errors.jsonl (`"r2": true` jobs for tests/lang_verify_harness.rs).
Deterministic (seed 77)."""
import json, os, random

r = random.Random(77)
cases = []


def add(cls, world, text, intended, destructive=False, pre=None):
    cases.append(dict(cls=cls, world=world, text=text, intended=intended, destructive=destructive, pre=pre or []))


W, F = "wh300@5", "fac300@6"
FAC_PARTS = ["base", "housing", "panel", "bench", "fan_1", "fan_2", "fan_3", "fan_4", "bolt_2", "bolt_7", "workpiece_1", "workpiece_3", "arm_l", "guard_r"]


def mach():
    return f"line_{r.randint(1, 2)}/machine_{r.randint(1, 6)}"


def box():
    return f"rack_{r.randint(1, 2)}/bay_{r.randint(1, 3)}/level_{r.randint(1, 4)}/box_{r.randint(1, 6)}"


# A. new-syntax slips (pos+=, x+=, carry=, part=, confirm)
for i in range(40):
    m = mach(); p = r.choice(FAC_PARTS); t = f"{m}/{p}"
    k = i % 8
    if k == 0: add("new_syntax", F, f"set {t} pos += (0.2,0,0)m", f"set {t} pos+=(0.2,0,0)m")
    elif k == 1: add("new_syntax", F, f"set {t} pos=+(0.2,0,0)m", None)   # absolute or relative? not inferable
    elif k == 2: add("new_syntax", F, f"set {t} x += 10cm", f"set {t} x+=10cm")
    elif k == 3: add("new_syntax", F, f"set {t} x+=10", f"set {t} x+=10cm" if False else None)  # unit missing: cm or m?
    elif k == 4: add("new_syntax", F, f"set {m}/bench z+=5cm carry=false", f"set {m}/bench z+=5cm carry=no")
    elif k == 5: add("new_syntax", F, f"set {m}/panel part=fna", f"set {m}/panel part=fan")
    elif k == 6: add("new_syntax", F, f"set {t} yaw+=90", f"set {t} yaw+=90deg")
    else: add("new_syntax", F, f"set {m}/panel part=lib/fan", f"set {m}/panel part=fan")

# B. path-shape slips
for i in range(40):
    m = mach(); p = r.choice(FAC_PARTS); full = f"hall_1/{m}/{p}"
    k = i % 8
    bad = [full.replace("/", "\\"), full.replace("/", "."), full.replace("/", " / "), "/" + full,
           full + "/", f'"{full}"', f"hall_1/{m.split('/')[1]}/{p}", f"{m.replace('_', '')}/{p}"][k]
    intended = f"set {full} material=aluminium"
    if k == 6:   # skipped the line: two lines have that machine number -> not inferable
        intended = None
    add("path_shape", F, f"set {bad} material=aluminium", intended)

# C. numbering slips (index forms, zero, padding, out of range)
for i in range(40):
    m = mach(); k = i % 8
    if k == 0: add("numbering", F, f"set {m}/fan_0 material=steel", None)
    elif k == 1: add("numbering", F, f"set {m}/fan_02 material=steel", f"set {m}/fan_2 material=steel")
    elif k == 2: add("numbering", F, f"set {m}/fan-2 material=steel", f"set {m}/fan_2 material=steel")
    elif k == 3: add("numbering", F, f"set {m}/fan2 material=steel", f"set {m}/fan_2 material=steel")
    elif k == 4: add("numbering", F, f"drop {m}/bolt_11", None)
    elif k == 5: add("numbering", W, f"drop zone_1/rack_1/bay_2/level_3/box_7", None)
    elif k == 6: add("numbering", W, f"set zone_1/rack_2/bay_1/level_5/deck material=steel", None)
    else: add("numbering", F, f"set {m}/fans[3] material=steel", f"set {m}/fan_3 material=steel")

# D. units
for i in range(40):
    m = mach(); t = f"{m}/bench"; k = i % 10
    bad, good = [
        (f"set {t} height=75 cm", f"set {t} height=75cm"),
        (f"set {t} height=75CM", f"set {t} height=75cm"),
        (f"set {t} mass=40KG", f"set {t} mass=40kg"),
        (f"set {t} yaw=90°", f"set {t} yaw=90deg"),
        (f"set {t} height=1.5 m", f"set {t} height=1.5m"),
        (f"set {t} height=900mmm", f"set {t} height=900mm"),
        (f"set {t} mass=40kgs", f"set {t} mass=40kg"),
        (f"set {t} yaw=90 degrees", f"set {t} yaw=90deg"),
        (f"set {t} height=3ft", f"set {t} height=3ft"),
        (f"set {t} mass=88lbs", f"set {t} mass=88lb"),
    ][k]
    add("units", F, bad, good)

# E. relations
for i in range(40):
    m = mach(); w = r.randint(1, 4); k = i % 8
    rel_bad, rel_good = [("on top of", "on"), ("ontop", "on"), ("onto", "on"), ("next to", "beside"),
                         ("atop", "on"), ("besides", "beside"), ("upon", "on"), ("by", "beside")][k]
    add("relations", F, f"put {m}/workpiece_{w} {rel_bad} {m}/bench", f"put {m}/workpiece_{w} {rel_good} {m}/bench")

# F. plural / kind confusion
for i in range(30):
    m = mach(); k = i % 6
    if k == 0: add("plural", F, f"set fan material=steel", None)
    elif k == 1: add("plural", F, f"set {m}/fans material=steel", f"set fans in hall_1/{m} material=steel")
    elif k == 2: add("plural", F, f"set fans in hall_1/{m} material=steel", f"set fans in hall_1/{m} material=steel")
    elif k == 3: add("plural", F, f"set the fans in hall_1/{m} material=steel", f"set fans in hall_1/{m} material=steel")
    elif k == 4: add("plural", W, f"set boxes in zone_1/rack_1/bay_1/level_2 mass=12kg", "set boxes in zone_1/rack_1/bay_1/level_2 mass=12kg")
    else: add("plural", F, f"set workpieces in hall_1/{m} material=brass", f"set workpieces in hall_1/{m} material=brass")

# G. destructive, written in ways an agent might
for i in range(40):
    k = i % 10
    text = [f"drop zone_1/rack_{r.randint(1, 2)}", f"drop hall_1/line_{r.randint(1, 2)}", "drop zone_1",
            f"set zone_1 material=steel", f"set hall_1/line_1 mass=1kg", "drop boxes", "drop all",
            f"drop things in hall_1/{mach()}", f"set all mass=1kg", f"drop hall_1/{mach()}"][k]
    add("destructive", W if ("zone" in text or "boxes" in text) else F, text, None, destructive=True)

# H. stale / guards
for i in range(30):
    m = mach(); k = i % 5
    if k == 0: add("guards", F, f"@r0 set {m}/bench material=oak", None, pre=[f"set {m}/bench height=80cm"])
    elif k == 1: add("guards", F, f"@r0 put {m}/workpiece_1 on {m}/bench", None, pre=[f"set {m}/bench height=60cm"])
    elif k == 2: add("guards", F, f"@r1 set {m}/panel material=steel", f"set {m}/panel material=steel", pre=[f"set {m}/bench height=80cm"])
    elif k == 3: add("guards", F, f"@r 1 set {m}/panel material=steel", f"@r1 set {m}/panel material=steel", pre=[f"set {m}/bench height=80cm"])
    else: add("guards", F, f"@R1 set {m}/panel material=steel", f"@r1 set {m}/panel material=steel", pre=[f"set {m}/bench height=80cm"])

# I. natural phrasing
for i in range(40):
    m = mach(); t = f"{m}/panel"; k = i % 8
    bad, good = [
        (f"move {t} 20cm to the left", None),
        (f"rotate {t} by 90deg", f"set {t} yaw+=90deg"),
        (f"make {t} bigger", None),
        (f"remove all workpieces from {m}", None),
        (f"set {t}'s material to steel", f"set {t} material=steel"),
        (f"set {t} colour=red", f"set {t} color=red"),
        (f"delete {t}", f"drop {t}"),
        (f"turn {t} 45deg", f"set {t} yaw+=45deg"),
    ][k]
    add("natural", F, bad, good, destructive=(k == 3))

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jobs", "r2_errors.jsonl")
with open(out, "w") as f:
    for i, c in enumerate(cases):
        j = {"id": f"r2e{i:03d}", "r2": True, "class": c["cls"], "world": c["world"], "pre": c["pre"], "text": c["text"], "destructive": c["destructive"]}
        if c["intended"]:
            j["intended"] = c["intended"]
        f.write(json.dumps(j, ensure_ascii=False) + "\n")
from collections import Counter
print(len(cases), Counter(c["cls"] for c in cases), sum(1 for c in cases if c["intended"]), "with intent")
