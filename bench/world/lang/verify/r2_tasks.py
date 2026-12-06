"""Round-2 fresh edit tasks (verifier's own generator) on three fresh worlds exported by
tests/lang_verify_r2_bench.rs::r2_export_worlds. Same spec format as the builder's tasks so
the builder's truth.py grades them unchanged; the `ours` statements are written by the
verifier from the card (no reads: a task gives full paths and numbers).
usage: python r2_tasks.py R2BENCH_DIR   (writes R2BENCH_DIR/tasks.json). Seed 2027."""
import json, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import edit_suite as es  # the builder's box/on_top helpers, for task selection only


def _near_placed(nodes):
    return es.placed(nodes)


_orig_free = es.free_on


def free_near(nodes, sup, size, skip):
    """es.free_on restricted to things whose box is within 3 m of the support (same answer)."""
    slo, shi = es.box_of(nodes, sup)
    sub = {p: n for p, n in nodes.items() if "position" not in n or n.get("library") or p.startswith("lib/") or n is sup or
           (abs(n["position"][0] - (slo[0] + shi[0]) / 2) < 3 and abs(n["position"][1] - (slo[1] + shi[1]) / 2) < 3)}
    return _orig_free(sub, sup, size, skip)

D = sys.argv[1]
r = random.Random(2027)
PER = 8
PLURAL = {"box": "boxes", "bench": "benches", "workpiece": "workpieces", "book": "books", "jar": "jars",
          "chair": "chairs", "fan": "fans", "bolt": "bolts", "stool": "stools", "deck": "decks", "panel": "panels"}
tasks = []
for wname in ["warehouse_400_71", "factory_1000_72", "apartments_3000_73"]:
    w = json.load(open(os.path.join(D, "worlds", wname + ".json")))
    nodes = {n["path"]: n for n in w["nodes"]}
    things = [n for n in es.placed(nodes)]
    stem = lambda n: es.nstem(n["path"].rsplit("/", 1)[1])
    parts = [n["path"] for n in w["nodes"] if n.get("library") and "box_min" in n]
    # Direct resting pairs once (bottom within 5 mm of a top, overlapping in plan).
    bx = {n["path"]: es.box_of(nodes, n) for n in things}
    def rests_on(n):
        lo, hi = bx[n["path"]]
        return any(abs(bx[m["path"]][0][2] - hi[2]) < 0.005 and min(bx[m["path"]][1][0], hi[0]) > max(bx[m["path"]][0][0], lo[0]) + 1e-6
                   and min(bx[m["path"]][1][1], hi[1]) > max(bx[m["path"]][0][1], lo[1]) + 1e-6 for m in things if m is not n)
    cand = [n for n in things if stem(n) in ("bench", "deck", "table", "bed", "counter", "wall_shelf")]
    r.shuffle(cand)
    supports = [n for n in cand[:60] if rests_on(n)]
    smalls = [n for n in things if stem(n) in ("workpiece", "box", "book", "jar", "vase")]
    tops = [n for n in things if stem(n) in ("bench", "deck", "table", "bed", "counter")]
    scopes = sorted({n["path"].rsplit("/", 2)[0] for n in things if n["path"].count("/") >= 2})
    k = 0
    def T(cls, spec, ours, brief):
        global k
        tasks.append({"id": f"{wname[:3]}{len(tasks):03d}", "world": wname, "things": len(things), "class": cls, "spec": spec, "ours": ours, "brief": brief})
    for _ in range(PER):   # move
        t = r.choice(supports); d = [round(r.uniform(-0.3, 0.3), 2), round(r.uniform(-0.3, 0.3), 2), 0]
        T("move", {"target": t["path"], "delta": d}, [f"set {t['path']} pos+=({d[0]},{d[1]},0)m"], f"Move {t['path']} by {tuple(d)} m with what rests on it.")
    n_ok = tries = 0
    while n_ok < PER and tries < 200:  # retarget
        tries += 1
        x, y = r.choice(smalls), r.choice(tops)
        lo, hi = es.box_of(nodes, x)
        if free_near(nodes, y, [hi[i] - lo[i] for i in range(3)], x) is None:
            continue
        T("retarget", {"target": x["path"], "support": y["path"]}, [f"put {x['path']} on {y['path']}"], f"Put {x['path']} on {y['path']}.")
        n_ok += 1
    for _ in range(PER):   # resize
        t = r.choice([n for n in things if stem(n) in ("bench", "panel", "table", "chair", "box", "stool", "deck")])
        h = r.choice([40, 55, 70, 85, 100])
        T("resize", {"target": t["path"], "height": h / 100}, [f"set {t['path']} height={h}cm"], f"Make {t['path']} {h} cm tall.")
    for _ in range(PER):   # replace
        t = r.choice(smalls + tops)
        p = r.choice([q for q in parts if q != t.get("part") and not q.startswith(("lib/wall", "lib/slab", "lib/half"))])
        T("replace", {"target": t["path"], "part": p}, [f"set {t['path']} part={p.split('/')[-1]}"], f"Replace {t['path']} by {p} in place.")
    for _ in range(PER):   # bulk
        sc = r.choice(scopes)
        cands = sorted({stem(n) for n in things if n["path"].startswith(sc + "/") and stem(n) in PLURAL})
        if not cands:
            continue
        st = r.choice(cands); m = r.choice(["walnut", "steel", "glass", "brass", "oak"])
        T("bulk", {"scope": sc, "stem": st, "material": m}, [f"set {PLURAL[st]} in {sc} material={m}"], f"Make every {st} under {sc} {m}.")
    for _ in range(PER):   # conditional
        sc = r.choice(scopes)
        cands = sorted({stem(n) for n in things if n["path"].startswith(sc + "/") and stem(n) in PLURAL})
        if not cands:
            continue
        st = r.choice(cands); z = r.choice([0.3, 0.8, 1.0, 1.5]); m = r.choice(["glass", "steel", "pine"])
        T("conditional", {"scope": sc, "stem": st, "material": m, "zmin": z}, [f"set {PLURAL[st]} in {sc} where elevation>{z}m material={m}"],
          f"Under {sc}, every {st} whose bottom is higher than {z} m becomes {m}.")
    n_ok = tries = 0
    while n_ok < PER and tries < 200:  # add
        tries += 1
        y = r.choice(tops); p = r.choice([q for q in parts if q.split('/')[-1] in ("box", "workpiece", "vase", "jar", "book", "fan", "lamp")] or parts)
        part = nodes[p]; size = [part["box_max"][i] - part["box_min"][i] for i in range(3)]
        if free_near(nodes, y, size, None) is None:
            continue
        path = y["path"].rsplit("/", 1)[0] + f"/{p.split('/')[-1]}_new_{len(tasks)}"
        T("add", {"path": path, "part": p, "support": y["path"]}, [f"make {path} : {p.split('/')[-1]}; put {path} on {y['path']}"], f"Add a {p} named {path} on {y['path']}.")
        n_ok += 1
    for _ in range(PER):   # remove
        t = r.choice(supports)
        T("remove", {"target": t["path"]}, [f"drop {t['path']}; drop things above {t['path']}"], f"Remove {t['path']} and everything resting on it.")
json.dump(tasks, open(os.path.join(D, "tasks.json"), "w"), indent=0)
from collections import Counter
print(len(tasks), Counter((t["world"], t["class"]) for t in tasks).most_common(3))
