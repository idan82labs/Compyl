"""Verifier's independent broken-statement corpus (not derived from the builder's mutation
operators). Writes jobs/c_errors.jsonl for tests/lang_verify_harness.rs.

Each case: class, broken text, intended statement (None when the intent cannot be inferred
from the text -- then the correct behaviour is an error that applies nothing and offers no
confident fix), and optional `pre` statements (stale-guard cases).

usage: python3 make_corpus.py   (deterministic, seed 2026)
"""
import json, os, random

HERE = os.path.dirname(os.path.abspath(__file__))
rnd = random.Random(2026)
A = ["apt_1", "apt_2", "apt_3"]
LIV = ["table", "sofa", "vase", "bookcase", "wall_shelf", "side_table", "chair_1", "chair_2", "chair_3", "chair_4"]
KIT = ["counter", "fridge", "jar_1", "jar_2", "jar_3", "stool_1", "stool_2"]
BED = ["bed", "wardrobe", "nightstand_l", "nightstand_r", "lamp_l", "lamp_r"]
ROOM = {"living": LIV, "kitchen": KIT, "bedroom": BED}
MATS = ["oak", "pine", "steel", "walnut", "glass", "beech"]
cases = []


def add(cls, text, intended, pre=None):
    cases.append({"class": cls, "text": text, "intended": intended, "pre": pre or []})


def thing(room=None):
    a = rnd.choice(A)
    r = room or rnd.choice(list(ROOM))
    return f"{a}/{r}/{rnd.choice(ROOM[r])}"


def typo(w):
    i = rnd.randrange(len(w))
    k = rnd.randrange(4)
    if k == 0 and len(w) > 3:
        return w[:i] + w[i + 1:]                      # deletion
    if k == 1 and i < len(w) - 1:
        return w[:i] + w[i + 1] + w[i] + w[i + 2:]    # transposition
    if k == 2:
        return w[:i] + w[i] + w[i:]                   # doubling
    return w[:i] + rnd.choice("aeiou") + w[i + 1:]    # substitution


# 1. typos in verbs, keys, relations, units, materials (intent clear)
for _ in range(45):
    t = thing(); m = rnd.choice(MATS); h = rnd.choice([70, 75, 80, 90])
    k = rnd.randrange(6)
    if k == 0:
        add("typo", f"{typo('set')} {t} material={m}", f"set {t} material={m}")
    elif k == 1:
        add("typo", f"set {t} {typo('material')}={m}", f"set {t} material={m}")
    elif k == 2:
        add("typo", f"set {t} {typo('height')}={h}cm", f"set {t} height={h}cm")
    elif k == 3:
        a = rnd.choice(A)
        add("typo", f"put {a}/living/vase {typo('beside')} {a}/living/sofa", f"put {a}/living/vase beside {a}/living/sofa")
    elif k == 4:
        add("typo", f"set {t} height={h}{rnd.choice(['cn', 'xm', 'cmm', 'mc'])}", f"set {t} height={h}cm")
    else:
        mm = rnd.choice(["walnut", "beech", "steel"])
        add("typo", f"set {t} material={typo(mm)}", f"set {t} material={mm}")

# 2. wrong units / missing units with a clear SI intent
for _ in range(45):
    a = rnd.choice(A); k = rnd.randrange(7)
    if k == 0:
        add("units", f"set {a}/living/table height=0.8", f"set {a}/living/table height=0.8m")
    elif k == 1:
        add("units", f"set {a}/living/table height=800", f"set {a}/living/table height=800mm")
    elif k == 2:
        add("units", f"set {a}/living/vase pos=(1,2,0)", f"set {a}/living/vase pos=(1,2,0)m")
    elif k == 3:
        add("units", f"set {a}/living/chair_2 yaw=1.57", f"set {a}/living/chair_2 yaw=1.57rad")
    elif k == 4:
        add("units", f"set {a}/living/table height=75kg", None)   # wrong dimension: intent unclear
    elif k == 5:
        add("units", f"rule gravity=1.62", "rule gravity=1.62m/s2")
    else:
        add("units", f"set {a}/kitchen/fridge mass=90 kg", f"set {a}/kitchen/fridge mass=90kg")

# 3. wrong order
for _ in range(45):
    t = thing(); m = rnd.choice(MATS); a = rnd.choice(A); k = rnd.randrange(5)
    if k == 0:
        add("order", f"set material={m} {t}", f"set {t} material={m}")
    elif k == 1:
        add("order", f"{t} set material={m}", f"set {t} material={m}")
    elif k == 2:
        add("order", f"put on {a}/living/table {a}/living/vase", f"put {a}/living/vase on {a}/living/table")
    elif k == 3:
        add("order", f"make lamp : {a}/living/lamp_2", f"make {a}/living/lamp_2 : lamp")
    else:
        add("order", f"drop {a}/living/vase {a}/living/chair_1", f"drop {a}/living/vase; drop {a}/living/chair_1")

# 4. unknown names near real ones (half: intended exists with a typo; half: the named thing
#    does not exist but a neighbour does -- no confident fix should be offered)
for i in range(46):
    a = rnd.choice(A)
    if i % 2 == 0:
        r = rnd.choice(list(ROOM)); n = rnd.choice(ROOM[r])
        bad = f"{a}/{r}/{typo(n)}" if rnd.random() < 0.6 else f"{a}/{typo(r)}/{n}"
        add("names", f"set {bad} material=oak", f"set {a}/{r}/{n} material=oak")
    else:
        bad = rnd.choice([f"{a}/living/chair_9", f"{a}/kitchen/jar_8", f"{a}/kitchen/stool_7",
                          f"{a}/bedroom/lamp", f"{a}/living/rug", f"{a}/kitchen/oven",
                          f"apt_9/living/table", f"{a}/bathroom/sink", f"{a}/living/tv",
                          f"{a}/bedroom/desk", f"{a}/living/book_9", f"{a}/kitchen/table"])
        add("names", rnd.choice([f"drop {bad}", f"set {bad} material=oak", f"put {bad} on {a}/living/table"]), None)

# 5. missing values (intent not inferable)
for _ in range(40):
    t = thing(); a = rnd.choice(A); k = rnd.randrange(6)
    add("missing", [f"set {t} height=", f"set {t}", f"put {a}/living/vase on", f"make {a}/kitchen/x :",
                    f"set {t} material= mass=2kg", f"pattern {a}/living/chair_1 around {a}/living/table count="][k], None)

# 6. wrong kinds (a value or target of the wrong kind)
for _ in range(45):
    a = rnd.choice(A); k = rnd.randrange(8)
    if k == 0:
        add("kinds", f"set {a}/living/table material=75cm", None)
    elif k == 1:
        add("kinds", f"set {a}/living/table height=oak", None)
    elif k == 2:
        add("kinds", f"put {a}/living/vase in {a}/living/table", f"put {a}/living/vase on {a}/living/table")
    elif k == 3:
        add("kinds", f"put {a}/kitchen on {a}/living/table", None)
    elif k == 4:
        add("kinds", f"set {a}/living/table count=3", None)
    elif k == 5:
        add("kinds", f"set {a}/living/chair_1 role=chair", None)
    elif k == 6:
        add("kinds", f"set {a}/living/table yaw=90cm", None)
    else:
        add("kinds", f"set {a}/living/sofa friction=0.5m", None)

# 7. stale revision guards (pre-edits move the revision; intended: refuse = nothing applied)
for i in range(45):
    a = rnd.choice(A); k = i % 5
    if k == 0:   # the same node changed after r0
        add("stale", f"@r0 set {a}/living/table material=steel", None, [f"set {a}/living/table height=80cm"])
    elif k == 1: # an untouched node: must apply
        add("stale", f"@r0 set {a}/living/sofa material=leather", f"set {a}/living/sofa material=leather", [f"set {a}/living/table height=80cm"])
    elif k == 2: # the support it reads changed (vase touched, table changed): refusal expected
        add("stale", f"@r0 put {a}/living/vase on {a}/living/table", None, [f"set {a}/living/table height=40cm"])
    elif k == 3: # a future revision
        add("stale", f"@r9 set {a}/living/sofa material=leather", None, [f"set {a}/living/table height=80cm"])
    else:        # a member added to a selector after r0
        add("stale", f"@r0 set chairs in {a}/living material=oak", None, [f"make {a}/living/chair_5 : like {a}/living/chair_1"])

# 8. ambiguous names / selectors (intent not inferable: several apartments match)
for _ in range(45):
    n = rnd.choice(["table", "sofa", "vase", "fridge", "counter", "bed", "wardrobe", "living/table", "kitchen/jar_1", "chair_2"])
    k = rnd.randrange(3)
    add("ambiguous", [f"set {n} material=oak", f"drop {n}", f"put {n} beside {rnd.choice(['sofa', 'bed', 'fridge'])}"][k], None)

# 9. mixed old/new syntax
for _ in range(45):
    a = rnd.choice(A); t = f"{a}/living/table"; k = rnd.randrange(8)
    if k == 0:
        add("mixed", f"set {t}.mass=30kg", f"set {t} mass=30kg")            # dotted form is in the EBNF
    elif k == 1:
        add("mixed", f"set {t}.mass=30", f"set {t} mass=30kg")
    elif k == 2:
        add("mixed", f"put {a}/living/vase on({t})", f"put {a}/living/vase on {t}")
    elif k == 3:
        add("mixed", f"world set {t} material=oak", f"set {t} material=oak")
    elif k == 4:
        add("mixed", f"set {t} mass=30kg material=oak gravity=1.62m/s2", f"set {t} mass=30kg material=oak; rule gravity=1.62m/s2")
    elif k == 5:
        add("mixed", f"place {a}/living/vase on({t})", f"put {a}/living/vase on {t}")
    elif k == 6:
        add("mixed", f"set {t} pos=(1,2,0)", f"set {t} pos=(1,2,0)m")
    else:
        add("mixed", f"set {t} height: 80cm", f"set {t} height=80cm")

# 10. natural-language slips
for _ in range(45):
    a = rnd.choice(A); t = f"{a}/living/table"; v = f"{a}/living/vase"; k = rnd.randrange(10)
    add("natural", [
        f"put the vase on the table",
        f"set {t} height to 80cm",
        f"set {t} height = 80 cm",
        f"remove {v}",
        f"move {v} onto {t}",
        f"set {t} height=80cm.",
        f"Set {t} material=oak",
        f"set {t} material to oak",
        f"put {v} on top of {t}",
        f"please drop {v}",
    ][k], [None, f"set {t} height=80cm", f"set {t} height=80cm", f"drop {v}", f"put {v} on {t}",
           f"set {t} height=80cm", f"set {t} material=oak", f"set {t} material=oak", f"put {v} on {t}",
           f"drop {v}"][k])

os.makedirs(os.path.join(HERE, "jobs"), exist_ok=True)
with open(os.path.join(HERE, "jobs", "c_errors.jsonl"), "w") as f:
    for i, c in enumerate(cases):
        j = {"id": f"e{i:03d}", "class": c["class"], "world": "apt150", "pre": c["pre"], "text": c["text"]}
        if c["intended"]:
            j["intended"] = c["intended"]
        f.write(json.dumps(j, ensure_ascii=False) + "\n")
from collections import Counter
print(len(cases), Counter(c["class"] for c in cases))
