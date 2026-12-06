"""Independent check of the verifier's campus world (tests/lang_verify_t32.rs output):
object counts, tokens per placed object (tiktoken o200k_base), and for each of the 10 global
edits: the addressed objects changed as asked, every other object's JSON record is
byte-identical. Reads only the engine's exports and the patch texts.
usage: python t32v_check.py DIR"""
import json, os, re, sys
import tiktoken
enc = tiktoken.get_encoding("o200k_base")
D = sys.argv[1]
P = json.load(open(os.path.join(D, "patches.json")))
log = open(os.path.join(D, "log.txt")).read()
ex = [json.load(open(os.path.join(D, f"export_{i}.json"))) for i in range(11)]
def recs(w):
    return {n["path"]: n for n in w["nodes"] if "position" in n and not n.get("library") and not n["path"].startswith("lib/")}
def stem(p):
    t = p.rsplit("/", 1)[1]; s = t.rstrip("0123456789")
    return t if (s == t or not s) else s.rstrip("_.-")
R0 = recs(ex[0])
build, edits = P[:-10], P[-10:]
replies = re.split(r"^>>> ", log, flags=re.M)[1:]
rtok = [len(enc.encode(r.split("\n", 2)[2])) for r in replies]
wtok = sum(len(enc.encode(p)) for p in build)
n = len(R0)
print(f"placed objects {n}; build: {len(build)} patches, {wtok} tokens written ({wtok / n:.2f}/object), {sum(rtok[:len(build)])} read ({sum(rtok[:len(build)]) / n:.2f}/object)")
print(re.search(r"BUILD .*", log).group(0), "|", re.search(r"FINAL .*", log).group(0))
def box(w, n):
    nodes = {x["path"]: x for x in w["nodes"]}
    b = n if "box_min" in n else nodes[n["part"]]
    s = n["scale"]
    return [n["position"][i] + b["box_min"][i] * s for i in range(3)], [n["position"][i] + b["box_max"][i] * s for i in range(3)]
def addressed(i, w):
    R = recs(w)
    e = edits[i]
    if e.startswith("set lamps"): return {p for p in R if stem(p) == "lamp"}
    if e.startswith("set desks"): return {p for p in R if stem(p) == "desk"}
    if "stem=book" in e: return {p for p in R if stem(p) == "book"}
    if e.startswith("drop things on"):
        sh = e.split()[-1]; sp = next(p for p in R if p.endswith(sh))
        lo, hi = box(w, R[sp])
        return {p for p in R if p != sp and abs(box(w, R[p])[0][2] - hi[2]) < 0.005 and box(w, R[p])[0][0] < hi[0] and box(w, R[p])[1][0] > lo[0] and box(w, R[p])[0][1] < hi[1] and box(w, R[p])[1][1] > lo[1]}
    if e.startswith("set chairs"):
        return {p for p in R if stem(p) == "chair" and (box(w, R[p])[0][0] + box(w, R[p])[1][0]) / 2 > 50}
    if e.startswith("set crates"): return {p for p in R if stem(p) == "crate"}
    if e.startswith("set plants"): return {p for p in R if stem(p) == "plant"}
    if e.startswith("set cabinets"): return {p for p in R if stem(p) == "cabinet"}
    return set()   # make each/rug (adds), rule
for i in range(10):
    A, B = recs(ex[i]), recs(ex[i + 1])
    ad = addressed(i, ex[i])
    changed = {p for p in A if p in B and json.dumps(A[p], sort_keys=True) != json.dumps(B[p], sort_keys=True)}
    removed = set(A) - set(B); added = set(B) - set(A)
    untouched_changed = (changed | removed) - ad
    not_done = {p for p in ad if p in B and p not in changed} if not edits[i].startswith("drop") else {p for p in ad if p in B}
    print(f"edit {i + 1:2d} `{edits[i]}`: addressed {len(ad)}, changed {len(changed)}, removed {len(removed)}, added {len(added)}; "
          f"untouched changed {len(untouched_changed)}; addressed but unchanged {len(not_done)}; in {len(enc.encode(edits[i]))} out {rtok[len(build) + i]}")
    for p in sorted(untouched_changed)[:3]: print("    untouched changed:", p)
    for p in sorted(not_done)[:3]: print("    not done:", p)
