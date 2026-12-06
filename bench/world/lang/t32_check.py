"""Independent rule check of the T32 district (docs/world/lang.md §9.2).

Reads only the exported worlds (schema forma.graph-export/1) that `lang_bench t32` wrote and
the transcript of statements; never calls the engine. Checks the programme counts per house,
that each of the 10 global edits did what it says, that every object the edit does not
address is byte-identical before and after, and counts tokens with o200k_base/cl100k_base.

usage: python t32_check.py DIR   (DIR = lang_bench t32 --out DIR)
"""
import json
import sys
from collections import Counter, defaultdict

import tiktoken

D = sys.argv[1]
E = {n: tiktoken.get_encoding(n) for n in ["o200k_base", "cl100k_base"]}
ok_all = True


def check(cond, msg):
    global ok_all
    if not cond:
        ok_all = False
        print("FAIL", msg)


def load(p):
    w = json.load(open(f"{D}/{p}"))
    return {n["path"]: n for n in w["nodes"]}


def stem(name):
    t = name.rstrip("0123456789")
    if t == name or not t:
        return name
    return t.rstrip("_.-")


def things(w):
    return {p: n for p, n in w.items() if "position" in n and not p.startswith("lib/")}


def house_of(p):
    s = p.split("/")
    return s[1] if len(s) > 1 and s[0] == "district" else None


def aabb(w, n):
    b = n if "box_min" in n else w[n["part"]]
    s = n["scale"]
    lo = [n["position"][i] + b["box_min"][i] * s for i in range(3)]
    hi = [n["position"][i] + b["box_max"][i] * s for i in range(3)]
    return lo, hi


built = load("built.json")
T = things(built)
per = defaultdict(Counter)
for p, n in T.items():
    h = house_of(p)
    s = p.split("/")
    room = s[2] if len(s) > 2 else "?"
    per[h][(room, stem(s[-1]))] += 1
want = {
    ("living", "table"): 1, ("living", "chair"): 4, ("living", "sofa"): 1, ("living", "shelf"): 1,
    ("living", "book"): 18, ("kitchen", "counter"): 1, ("kitchen", "jar"): 6, ("kitchen", "stool"): 3,
    ("kitchen", "fridge"): 1, ("bedroom", "bed"): 1, ("bedroom", "nightstand"): 1,
    ("bedroom", "lamp"): 1, ("bedroom", "wardrobe"): 1, ("bedroom", "shelf"): 1, ("bedroom", "book"): 18,
}
for room in ["living", "kitchen", "bedroom"]:
    for w in ["wall_n", "wall_e", "wall_w", "wall_s_a", "wall_s_b", "door", "floor"]:
        want[(room, stem(w))] = want.get((room, stem(w)), 0) + 1
check(len(per) == 64, f"houses {len(per)}")
bad = 0
for h, c in per.items():
    for k, v in want.items():
        if c.get(k, 0) != v:
            bad += 1
            if bad < 5:
                print("count", h, k, c.get(k, 0), "want", v)
check(bad == 0, f"{bad} programme counts differ")
print(f"built: {len(T)} placed things in {len(per)} houses; programme counts {'ok' if bad == 0 else 'DIFFER'}")

summary = json.load(open(f"{D}/summary.json"))
edits = [e["edit"] for e in summary["edits"]]


def kitchen_area(w, h):
    xs, ys = [], []
    for p, n in things(w).items():
        if p.startswith(f"district/{h}/kitchen/") and p.count("/") == 3:
            lo, hi = aabb(w, n)
            xs += [lo[0], hi[0]]
            ys += [lo[1], hi[1]]
    return (max(xs) - min(xs)) * (max(ys) - min(ys))


rows = []
for k, e in enumerate(edits):
    a = load(f"edit_{k}_before.json")
    b = load(f"edit_{k}_after.json")
    ta, tb = things(a), things(b)
    addressed = set()
    added = set(tb) - set(ta)
    removed = set(ta) - set(tb)
    if k == 0:  # islands in kitchens >= 14 m2
        big = {h for h in per if kitchen_area(a, h) >= 14 - 1e-6}
        isl = {p for p in added if p.endswith("/island")}
        check({house_of(p) for p in isl} == big and all(p.split("/")[2] == "kitchen" for p in isl), "islands")
        for p in isl:
            lo, hi = aabb(b, tb[p])
            for q, n in tb.items():
                if q != p and house_of(q) == house_of(p):
                    l2, h2 = aabb(b, n)
                    ov = all(min(hi[i], h2[i]) - max(lo[i], l2[i]) > 1e-3 for i in range(3))
                    check(not ov, f"island {p} overlaps {q}")
        check(not removed and added == isl, "edit 0 adds only islands")
    elif k in (1, 3, 5, 8):  # material of a stem
        st, mat = {1: ("chair", "pine"), 3: ("jar", "ceramic"), 5: ("wardrobe", "walnut"), 8: ("sofa", "leather")}[k]
        addressed = {p for p in ta if stem(p.split("/")[-1]) == st}
        check(all(tb[p].get("material") == mat for p in addressed) and addressed, f"edit {k} material")
    elif k == 2:  # tables 76 cm tall
        addressed = {p for p in ta if stem(p.split("/")[-1]) == "table"}
        for p in addressed:
            lo, hi = aabb(b, tb[p])
            l0, h0 = aabb(a, ta[p])
            check(abs(hi[2] - lo[2] - 0.76) < 1e-6 and abs(lo[2] - l0[2]) < 1e-9, f"table {p}")
    elif k == 4:  # rugs in living rooms
        rug = {p for p in added if p.endswith("/rug")}
        check(len(rug) == 64 and all(p.split("/")[2] == "living" for p in rug), "rugs")
        for p in rug:
            lo, hi = aabb(b, tb[p])
            check(abs(hi[0] - lo[0] - 1.6) < 1e-6 and abs(hi[1] - lo[1] - 1.2) < 1e-6, f"rug size {p}")
        check(not removed and added == rug, "edit 4 adds only rugs")
    elif k == 6:  # clear house 1's counter
        on = {p for p in ta if p.startswith("district/house_1/kitchen/counter/jars/")}
        check(removed == on and len(on) == 6 and not added, "counter cleared")
    elif k == 7:  # beds 1.8 m wide
        addressed = {p for p in ta if stem(p.split("/")[-1]) == "bed"}
        for p in addressed:
            lo, hi = aabb(b, tb[p])
            l0, h0 = aabb(a, ta[p])
            check(abs(hi[0] - lo[0] - 1.8) < 1e-6 and abs((lo[0] + hi[0]) - (l0[0] + h0[0])) < 1e-9, f"bed {p}")
    elif k == 9:  # rule only
        pass
    if k not in (0, 4, 6):
        check(not added and not removed, f"edit {k} adds/removes nothing")
    # Every object the edit does not address is byte-identical (mass is derived: excluded
    # only for addressed objects, whose material may change it).
    same = 0
    diff = []
    for p in set(ta) & set(tb):
        if p in addressed:
            continue
        x = {kk: v for kk, v in ta[p].items()}
        y = {kk: v for kk, v in tb[p].items()}
        if json.dumps(x, sort_keys=True) == json.dumps(y, sort_keys=True):
            same += 1
        else:
            diff.append(p)
    check(not diff, f"edit {k}: {len(diff)} untouched objects changed, e.g. {diff[:3]}")
    e_in = {n: len(enc.encode(e)) for n, enc in E.items()}
    rep = summary["edits"][k]["reply"]
    e_out = {n: len(enc.encode(rep)) for n, enc in E.items()}
    rows.append((k, e, len(addressed) or len(added) or len(removed), same, len(diff), e_in, e_out))

tr = json.load(open(f"{D}/transcript.json"))
build = tr[: summary["patches"]]
tin = {n: sum(len(enc.encode(x["input"])) for x in build) for n, enc in E.items()}
tout = {n: sum(len(enc.encode(x["reply"])) for x in build) for n, enc in E.items()}
placed = summary["placed_things"]
print(f"build: {summary['patches']} patches, {placed} placed things, {summary['build_ms']:.0f} ms")
for n in E:
    print(f"  {n}: input {tin[n]} tokens ({tin[n] / placed:.2f}/object), replies {tout[n]} ({tout[n] / placed:.2f}/object)")
print(f"findings after build: {summary['findings_after_build']}; after edits: {summary['findings_after_edits']}")
print("| # | edit | objects addressed | untouched identical | untouched changed | in o200k | out o200k |")
print("|---:|---|---:|---:|---:|---:|---:|")
for k, e, n, same, nd, ei, eo in rows:
    print(f"| {k + 1} | `{e}` | {n} | {same} | {nd} | {ei['o200k_base']} | {eo['o200k_base']} |")
print("T32 CHECK", "PASS" if ok_all else "FAIL")
