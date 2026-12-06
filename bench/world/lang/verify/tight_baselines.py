"""Verifier's tighter baselines for the edit suite (docs/world/lang.md §9.1).

1. blender_tight: Blender Python a competent user would write per task class (no generic
   helper library pasted into every script; uses the exporter's facts: object origin at the
   base centre, objects named by full path, one material slot). Run on the same .blend files
   with the builder's runner and graded by the builder's truth.py (unchanged).
2. json_grep: a JSON-file agent that reads only the records it needs (grep/jq of the target's
   room, its support's room, the parts involved, or the matching stems) instead of the whole
   file, then sends the same RFC 6902 patch as the builder's json_patch arm. `out` = tokens of
   those records; `in` = the patch plus a 12-token grep command per read; calls = reads + 1.
3. ours_fair: ours plus the read the builder's reference solution silently relied on: the
   `move` and `replace` statements use the thing's current position (absolute `pos=`/`at=`),
   which the brief does not give; an agent must read it first (`ask where is <path>`, cost
   measured on the same world by tests/lang_verify_harness.rs, job file e_where.jsonl).

usage: python tight_baselines.py EDITS_DIR BLENDER_PY OUT_DIR
  EDITS_DIR = the builder's `lang_bench edits --out` directory after edit_suite.py ran
  (it holds blend/<world>.blend).
"""
import json, os, subprocess, sys
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
LANG = os.path.join(HERE, "..")
sys.path.insert(0, LANG)
import truth  # noqa: E402  (the builder's checker, unchanged)
import edit_suite as es  # noqa: E402  (the builder's JSON edit + patch code, reused as is)
import tiktoken

enc = tiktoken.get_encoding("o200k_base")


def tk(s):
    return len(enc.encode(s, disallowed_special=()))


PRE = "import bpy\nfrom mathutils import Vector as V\nO=bpy.data.objects\n"
BB = "def B(o):\n c=[o.matrix_world@V(v) for v in o.bound_box];return [min(p[i] for p in c) for i in(0,1,2)],[max(p[i] for p in c) for i in(0,1,2)]\n"
TOP = ("m=[O[{t}]];i=0\nwhile i<len(m):\n l,h=B(m[i]);i+=1\n for o in O:\n  if o.type=='MESH' and o not in m:\n"
       "   a,b=B(o)\n   if abs(a[2]-h[2])<.005 and min(b[0],h[0])>max(a[0],l[0]) and min(b[1],h[1])>max(a[1],l[1]):m.append(o)\n")
FREE = ("def F(y,s,k):\n L,H=B(y);ob=[B(o) for o in O if o.type=='MESH' and o!=k]\n"
        " for i,j in sorted([(i,j) for i in range(21) for j in range(21)],key=lambda p:(p[0]-10)**2+(p[1]-10)**2):\n"
        "  x=L[0]+s[0]/2+(H[0]-L[0]-s[0])*i/20;y=L[1]+s[1]/2+(H[1]-L[1]-s[1])*j/20\n"
        "  lo=(x-s[0]/2,y-s[1]/2,H[2]);hi=(x+s[0]/2,y+s[1]/2,H[2]+s[2])\n"
        "  if not any(all(min(hi[k],b[k])-max(lo[k],a[k])>1e-3 for k in(0,1,2)) for a,b in ob):return x,y,H[2]\n")
SAVE = "bpy.ops.wm.save_mainfile()\n"


def blender_tight(task):
    s, c = task["spec"], task["class"]
    q = json.dumps
    if c == "move":
        d = s["delta"]
        return PRE + BB + TOP.format(t=q(s["target"])) + f"for o in m:o.location+=V(({d[0]},{d[1]},{d[2]}))\n"
    if c == "remove":
        return PRE + BB + TOP.format(t=q(s["target"])) + "for o in m:O.remove(o)\n"
    if c == "resize":
        return f"import bpy\no=bpy.data.objects[{q(s['target'])}];o.scale.z*={s['height']}/o.dimensions.z\n"
    if c == "replace":
        return f"import bpy\nbpy.data.objects[{q(s['target'])}].data=bpy.data.meshes[{q(s['part'].split('/')[-1])}]\n"
    if c in ("bulk", "conditional"):
        cond = f" and o.matrix_world.translation.z>{s['zmin']}" if c == "conditional" else ""
        return ("import bpy\nD=bpy.data\nm=D.materials.get(" + q(s["material"]) + ") or D.materials.new(" + q(s["material"]) + ")\nfor o in D.objects:\n"
                f" if o.name.startswith({q(s['scope'] + '/')}) and o.name.split('/')[-1].rstrip('0123456789').rstrip('_.-')=={q(s['stem'])}{cond}:o.material_slots[0].material=m\n")
    if c == "retarget":
        return PRE + BB + FREE + (f"x=O[{q(s['target'])}];l,h=B(x)\nu,v,z=F(O[{q(s['support'])}],[h[i]-l[i] for i in(0,1,2)],x)\n"
                                  "x.location+=V((u-(l[0]+h[0])/2,v-(l[1]+h[1])/2,z-l[2]))\n")
    if c == "add":
        room = s["path"].rsplit("/", 1)[0]
        return PRE + BB + FREE + (f"me=bpy.data.meshes[{q(s['part'].split('/')[-1])}];w=[p.co for p in me.vertices]\n"
                                  "l=[min(p[i] for p in w) for i in(0,1,2)];h=[max(p[i] for p in w) for i in(0,1,2)]\n"
                                  f"u,v,z=F(O[{q(s['support'])}],[h[i]-l[i] for i in(0,1,2)],None)\n"
                                  f"n=O.new({q(s['path'])},me);bpy.data.collections[{q(room)}].objects.link(n);n['graph_path']={q(s['path'])}\n"
                                  "n.location=(u-(l[0]+h[0])/2,v-(l[1]+h[1])/2,z-l[2])\n")
    raise ValueError(c)


def json_grep_out(task, world):
    """Records a grep-reading JSON agent must read; returns (tokens, reads)."""
    nodes = world["nodes"]
    s, c = task["spec"], task["class"]
    room = lambda p: p.rsplit("/", 1)[0] + "/"
    sel, reads = [], 0
    def take(pred):
        nonlocal reads
        reads += 1
        sel.extend(n for n in nodes if pred(n))
    if c in ("move", "remove"):
        take(lambda n: n["path"].startswith(room(s["target"])))
    elif c == "retarget":
        take(lambda n: n["path"].startswith(room(s["support"])) or n["path"] == s["target"])
        t = next(n for n in nodes if n["path"] == s["target"])
        take(lambda n: n["path"] == t.get("part"))
    elif c == "resize":
        t = next(n for n in nodes if n["path"] == s["target"])
        take(lambda n: n["path"] in (s["target"], t.get("part")))
    elif c == "replace":
        take(lambda n: n["path"] in (s["target"], s["part"]))
    elif c == "bulk":
        take(lambda n: n["path"].startswith(s["scope"] + "/") and es.nstem(n["path"].rsplit("/", 1)[1]) == s["stem"])
    elif c == "conditional":
        take(lambda n: (n["path"].startswith(s["scope"] + "/") and es.nstem(n["path"].rsplit("/", 1)[1]) == s["stem"]) or n["path"].startswith("lib/" + s["stem"]))
    elif c == "add":
        take(lambda n: n["path"].startswith(room(s["support"])) or n["path"] == s["part"])
    # One record per line, compact (what `jq -c` or `grep` prints).
    text = "\n".join(json.dumps(n, separators=(",", ":")) for n in sel)
    return tk(text), reads


def main():
    d, bpy_py, out = sys.argv[1], sys.argv[2], sys.argv[3]
    os.makedirs(out, exist_ok=True)
    tasks = json.load(open(os.path.join(d, "tasks.json")))
    worlds = {w: json.load(open(os.path.join(d, "worlds", w + ".json"))) for w in {t["world"] for t in tasks}}
    # Blender tight arm.
    res = {}
    for w in worlds:
        jobs = [{"id": t["id"], "script": blender_tight(t)} for t in tasks if t["world"] == w]
        jp = os.path.join(out, w + "_tight_jobs.json")
        json.dump(jobs, open(jp, "w"))
        od = os.path.join(out, "tight_out")
        r = subprocess.run([bpy_py, os.path.join(LANG, "blend_runner.py"), os.path.join(d, "blend", w + ".blend"), jp, od],
                           cwd=out, capture_output=True, text=True)
        if r.returncode:
            print(r.stdout[-1500:], r.stderr[-1500:])
            raise SystemExit("runner failed")
        times = json.load(open(os.path.join(od, "_times.json")))
        for t in tasks:
            if t["world"] == w:
                after = json.load(open(os.path.join(od, t["id"] + ".json")))
                ok, why = truth.check(t, worlds[w], after, 1e-4)
                err = times[t["id"]][1]
                res[t["id"]] = (ok and not err, err or why)
    where = {}
    wp = os.path.join(out, "e_where.out.jsonl")
    if os.path.exists(wp):
        for l in open(wp):
            j = json.loads(l)
            where[j["id"]] = (tk(j["text"]), tk(j["reply"]))
    rows = []
    for t in tasks:
        w = worlds[t["world"]]
        sc = blender_tight(t) + SAVE + "print('ok')\n"
        jw = es.json_edit(t, w)
        ops = es.json_patch(w, jw)
        gout, reads = json_grep_out(t, w)
        oi, oo = tk(t["ours"]["input"]), tk(t["ours"]["reply"])
        extra = where.get(t["id"], (0, 0)) if t["class"] in ("move", "replace") else (0, 0)
        rows.append({
            "id": t["id"], "class": t["class"], "things": t["things"],
            "ours": oi + oo,
            "ours_fair": oi + oo + extra[0] + extra[1], "ours_fair_calls": 1 + (1 if t["class"] in ("move", "replace") else 0),
            "blender_tight": tk(sc) + tk("ok\n"), "blender_tight_ok": res[t["id"]][0], "blender_tight_why": res[t["id"]][1],
            "json_grep": tk(json.dumps(ops, separators=(",", ":"))) + 12 * reads + gout, "json_grep_calls": reads + 1,
            "json_grep_ok": truth.check(t, w, es.apply_patch(w, ops), 1e-9)[0],
        })
    json.dump(rows, open(os.path.join(out, "tight.json"), "w"), indent=0)
    med = lambda v: sorted(v)[len(v) // 2]
    L = ["| class | things | ours | ours+read | blender (builder) | blender tight (x ours+read) | json_grep (x) |", "|---|---:|---:|---:|---:|---:|---:|"]
    builder = {r["id"]: r for r in json.load(open(os.path.join(d, "..", "suite_out", "edit_suite.json")))} if os.path.exists(os.path.join(d, "..", "suite_out", "edit_suite.json")) else {}
    g = defaultdict(list)
    for r in rows:
        g[(r["class"], r["things"])].append(r)
    for (c, n), rs in sorted(g.items()):
        o, of = med([r["ours"] for r in rs]), med([r["ours_fair"] for r in rs])
        bt, jg = med([r["blender_tight"] for r in rs]), med([r["json_grep"] for r in rs])
        bb = med([builder[r["id"]]["blender"]["in"]["o200k_base"] + builder[r["id"]]["blender"]["out"]["o200k_base"] for r in rs]) if builder else "-"
        L.append(f"| {c} | {n} | {o} | {of} | {bb} | {bt} ({bt / of:.1f}) | {jg} ({jg / of:.1f}) |")
    allr = rows
    L.append(f"| **all** | | {med([r['ours'] for r in allr])} | {med([r['ours_fair'] for r in allr])} | "
             f"{med([builder[r['id']]['blender']['in']['o200k_base'] + builder[r['id']]['blender']['out']['o200k_base'] for r in allr]) if builder else '-'} | "
             f"{med([r['blender_tight'] for r in allr])} | {med([r['json_grep'] for r in allr])} |")
    L.append(f"\nblender_tight truth ok: {sum(r['blender_tight_ok'] for r in rows)}/{len(rows)}; json_grep (patch) truth ok: {sum(r['json_grep_ok'] for r in rows)}/{len(rows)}")
    for r in rows:
        if not r["blender_tight_ok"]:
            L.append(f"- {r['id']} {r['class']}: {r['blender_tight_why']}")
    open(os.path.join(out, "tight.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
