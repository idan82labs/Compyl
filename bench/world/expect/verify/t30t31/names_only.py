"""Answers the T30 questions from node NAMES only (no positions, sizes, masses, cameras):
what an agent could answer without any spatial query. usage: names_only.py questions.json world.json > answers.json"""
import json, re, sys
qs = json.load(open(sys.argv[1]))["questions"]
paths = [n["path"] for n in json.load(open(sys.argv[2]))["nodes"]]
stem = lambda p: re.sub(r"_\d+$|_[lr]$", "", p.rsplit("/", 1)[-1])
# everyday knowledge of what stands on what (an LLM has this prior)
ON = {"wall_shelf": "book", "shelf": "book", "counter": "jar", "nightstand": "lamp", "side_table": "vase"}
ans = []
for q in qs:
    t = q["question"]; k = q["kind"]; ps = re.findall(r"[\w/]+/[\w]+", t)
    a = None
    if k == "on":
        x = ps[0]; room = x.rsplit("/", 1)[0]; nm = x.rsplit("/", 1)[1]
        want = ON.get(stem(x)) or ON.get(nm)
        side = nm[-2:] if nm.endswith(("_l", "_r")) else None
        a = [p.rsplit("/", 1)[1] for p in paths if p.startswith(room + "/") and p.count("/") == x.count("/")
             and stem(p) == want and (side is None or p.endswith(side))]
    elif k == "count":
        m = re.search(r"How many (\w+?)s are in the (\w+) of ([\w/]+)\?", t)
        kind, room, apt = m.group(1), m.group(2), m.group(3)
        a = sum(1 for p in paths if p.startswith(f"{apt}/{room}/") and stem(p) == kind and p.count("/") == apt.count("/") + 2)
    elif k in ("supported", "fits", "visible"):
        a = True
    elif k == "near":
        x = ps[0]; room = x.rsplit("/", 1)[0]
        a = [p.rsplit("/", 1)[1] for p in paths if p.startswith(room + "/") and stem(p) == "chair" and p.count("/") == x.count("/")] + ["slab"]
    elif k == "between":
        a = []
    if a is not None:
        ans.append({"id": q["id"], "answer": a})
print(json.dumps({"answers": ans}))
