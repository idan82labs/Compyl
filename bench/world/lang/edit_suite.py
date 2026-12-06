"""The edit suite (docs/world/lang.md §9.1): 200 seeded edit tasks, three interfaces.

usage: python edit_suite.py DIR [--blender PYTHON] [--briefs OUTDIR] [--results OUTDIR]
  DIR = `lang_bench edits --out DIR` (tasks.json, worlds/, ours/)
  --blender: a Python with the `bpy` module (Blender as a module) to run the Blender arm.

Interfaces and their scripted reference solutions (the *minimum* an agent must send and read):
  ours        one `world` call with our statement; reads our reply.
  blender     one call running a Blender Python script on the same world exported to .blend
              (bench/world/scale/export_blend.py); reads "ok".
  json_whole  reads the whole scene JSON, writes the whole edited file back (2 calls).
  json_patch  reads the whole scene JSON (to find indices), sends an RFC 6902 patch (2 calls).
Every result is graded by truth.py against the exported world (ours: the engine's export
after our statement; json: the edited file; blender: dump_blend.py of the saved scene).
Tokens: tiktoken o200k_base and cl100k_base (the owner's model tokenizer is not available).
"""
import copy
import json
import math
import os
import subprocess
import sys
from collections import defaultdict

import tiktoken

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import truth  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
EXPORT_BLEND = os.path.join(HERE, "..", "scale", "export_blend.py")
E = {n: tiktoken.get_encoding(n) for n in ["o200k_base", "cl100k_base"]}


def tok(s):
    return {n: len(e.encode(s, disallowed_special=())) for n, e in E.items()}


def arg(k, d=None):
    a = sys.argv
    return a[a.index(k) + 1] if k in a else d


# ----------------------------------------------------------------------------------------
# JSON reference solutions (their own geometry code, separate from truth.py)
# ----------------------------------------------------------------------------------------


def nstem(name):
    t = name.rstrip("0123456789")
    return name if (t == name or not t) else t.rstrip("_.-")


def qrot(q, v):
    x, y, z, w = q
    # Rotation matrix of a unit quaternion applied to v.
    return [
        (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - z * w) * v[1] + 2 * (x * z + y * w) * v[2],
        2 * (x * y + z * w) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - x * w) * v[2],
        2 * (x * z - y * w) * v[0] + 2 * (y * z + x * w) * v[1] + (1 - 2 * (x * x + y * y)) * v[2],
    ]


def box_of(nodes, n):
    b = n if "box_min" in n else nodes[n["part"]]
    s = n.get("scale", 1.0)
    q = n.get("rotation_xyzw", [0, 0, 0, 1])
    lo, hi = [math.inf] * 3, [-math.inf] * 3
    for k in range(8):
        c = [(b["box_max"] if k >> i & 1 else b["box_min"])[i] * s for i in range(3)]
        w = qrot(q, c)
        for i in range(3):
            lo[i] = min(lo[i], w[i] + n["position"][i])
            hi[i] = max(hi[i], w[i] + n["position"][i])
    return lo, hi


def is_lib(nodes, p):
    return any(nodes.get("/".join(p.split("/")[:k]), {}).get("library") for k in range(1, p.count("/") + 2))


def placed(nodes):
    return [n for n in nodes.values() if "position" in n and not is_lib(nodes, n["path"])]


def on_top(nodes, root):
    res, todo = [], [root]
    while todo:
        b = todo.pop()
        blo, bhi = box_of(nodes, b)
        for n in placed(nodes):
            if n is root or n in res:
                continue
            lo, hi = box_of(nodes, n)
            if abs(lo[2] - bhi[2]) < 0.005 and min(hi[0], bhi[0]) > max(lo[0], blo[0]) + 1e-6 and min(hi[1], bhi[1]) > max(lo[1], blo[1]) + 1e-6:
                res.append(n)
                todo.append(n)
    return res


def free_on(nodes, sup, size, skip):
    slo, shi = box_of(nodes, sup)
    hx, hy = size[0] / 2, size[1] / 2
    others = [box_of(nodes, n) for n in placed(nodes) if n is not skip]
    cands = sorted(((i, j) for i in range(21) for j in range(21)), key=lambda p: (p[0] - 10) ** 2 + (p[1] - 10) ** 2)
    for i, j in cands:
        cx = slo[0] + hx + (shi[0] - slo[0] - 2 * hx) * i / 20
        cy = slo[1] + hy + (shi[1] - slo[1] - 2 * hy) * j / 20
        lo, hi = (cx - hx, cy - hy, shi[2]), (cx + hx, cy + hy, shi[2] + size[2])
        if not any(all(min(hi[k], b[k]) - max(lo[k], a[k]) > 1e-3 for k in range(3)) for a, b in others):
            return cx, cy, shi[2]
    return None


def json_edit(task, world):
    w = copy.deepcopy(world)
    nodes = {n["path"]: n for n in w["nodes"]}
    s, c = task["spec"], task["class"]
    if c == "move":
        t = nodes[s["target"]]
        for n in [t] + on_top(nodes, t):
            n["position"] = [n["position"][i] + s["delta"][i] for i in range(3)]
    elif c == "retarget":
        x, y = nodes[s["target"]], nodes[s["support"]]
        lo, hi = box_of(nodes, x)
        size = [hi[i] - lo[i] for i in range(3)]
        cx, cy, z = free_on(nodes, y, size, x)
        x["position"] = [x["position"][0] + cx - (lo[0] + hi[0]) / 2, x["position"][1] + cy - (lo[1] + hi[1]) / 2, x["position"][2] + z - lo[2]]
    elif c == "resize":
        t = nodes[s["target"]]
        b = t if "box_min" in t else nodes[t["part"]]
        lo, hi = box_of(nodes, t)
        f = s["height"] / (hi[2] - lo[2])
        # Keep the base: the bottom of the local box stays, its height scales.
        t["box_min"] = list(b["box_min"])
        t["box_max"] = [b["box_max"][0], b["box_max"][1], b["box_min"][2] + (b["box_max"][2] - b["box_min"][2]) * f]
    elif c == "replace":
        t = nodes[s["target"]]
        t["part"] = s["part"]
        t["material"] = nodes[s["part"]].get("material")
        if "base" in s:  # same bottom centre with the new part's box
            t.pop("box_min", None)
            t.pop("box_max", None)
            lo, hi = box_of(nodes, t)
            bc = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]
            t["position"] = [t["position"][i] + s["base"][i] - bc[i] for i in range(3)]
    elif c in ("bulk", "conditional"):
        for n in placed(nodes):
            if n["path"].startswith(s["scope"] + "/") and nstem(n["path"].rsplit("/", 1)[1]) == s["stem"]:
                if c == "conditional" and not box_of(nodes, n)[0][2] > s["zmin"]:
                    continue
                n["material"] = s["material"]
    elif c == "add" and "copy_of" in s:
        src = nodes[s["copy_of"]]
        n = copy.deepcopy(src)
        n["path"] = s["path"]
        lo, hi = box_of(nodes, src)
        cx, cy, z = free_on(nodes, nodes[s["support"]], [hi[i] - lo[i] for i in range(3)], None)
        n["position"] = [src["position"][0] + cx - (lo[0] + hi[0]) / 2, src["position"][1] + cy - (lo[1] + hi[1]) / 2, src["position"][2] + z - lo[2]]
        w["nodes"].append(n)
    elif c == "add":
        y = nodes[s["support"]]
        part = nodes[s["part"]]
        size = [part["box_max"][i] - part["box_min"][i] for i in range(3)]
        cx, cy, z = free_on(nodes, y, size, None)
        w["nodes"].append({
            "path": s["path"], "kind": "use", "part": s["part"],
            "position": [cx - (part["box_min"][0] + part["box_max"][0]) / 2, cy - (part["box_min"][1] + part["box_max"][1]) / 2, z - part["box_min"][2]],
            "rotation_xyzw": [0, 0, 0, 1], "scale": 1.0, "role": "dynamic", "material": part.get("material"),
        })
    elif c == "remove":
        t = nodes[s["target"]]
        gone = {id(t)} | {id(n) for n in on_top(nodes, t)}
        w["nodes"] = [n for n in w["nodes"] if id(n) not in gone]
    return w


def json_patch(a, b):
    """RFC 6902 ops turning a into b (nodes matched by path; index paths as a file editor
    sees them; removals from the end so indices stay valid)."""
    ia = {n["path"]: i for i, n in enumerate(a["nodes"])}
    ib = {n["path"]: n for n in b["nodes"]}
    ops = []
    for p, i in ia.items():
        if p in ib:
            na, nb = a["nodes"][i], ib[p]
            for k in sorted(set(na) | set(nb)):
                if k not in nb:
                    ops.append({"op": "remove", "path": f"/nodes/{i}/{k}"})
                elif na.get(k) != nb[k]:
                    ops.append({"op": "replace" if k in na else "add", "path": f"/nodes/{i}/{k}", "value": nb[k]})
    for p, i in sorted(ia.items(), key=lambda x: -x[1]):
        if p not in ib:
            ops.append({"op": "remove", "path": f"/nodes/{i}"})
    for p, n in ib.items():
        if p not in ia:
            ops.append({"op": "add", "path": "/nodes/-", "value": n})
    return ops


def apply_patch(doc, ops):
    d = copy.deepcopy(doc)
    for o in ops:
        parts = o["path"].strip("/").split("/")
        cur = d
        for p in parts[:-1]:
            cur = cur[int(p)] if isinstance(cur, list) else cur[p]
        last = parts[-1]
        if isinstance(cur, list):
            if o["op"] == "remove":
                cur.pop(int(last))
            elif last == "-":
                cur.append(o["value"])
            else:
                cur[int(last)] = o["value"]
        elif o["op"] == "remove":
            del cur[last]
        else:
            cur[last] = o["value"]
    return d


# ----------------------------------------------------------------------------------------
# Blender reference scripts
# ----------------------------------------------------------------------------------------

PRE = """import bpy
from mathutils import Vector
O=bpy.data.objects
def bb(o):
    bpy.context.view_layer.update()
    c=[o.matrix_world@Vector(v) for v in o.bound_box]
    return [min(p[i] for p in c) for i in range(3)],[max(p[i] for p in c) for i in range(3)]
"""
ON_TOP = """def on_top(t):
    res=[t];i=0
    while i<len(res):
        lo,hi=bb(res[i]);i+=1
        for o in O:
            if o.type=='MESH' and o not in res:
                a,b=bb(o)
                if abs(a[2]-hi[2])<.005 and min(b[0],hi[0])-max(a[0],lo[0])>1e-6 and min(b[1],hi[1])-max(a[1],lo[1])>1e-6:res.append(o)
    return res
"""
FREE = """def free_on(y,s,skip):
    yl,yh=bb(y);hx,hy=s[0]/2,s[1]/2
    ob=[bb(o) for o in O if o.type=='MESH' and o is not skip]
    for i,j in sorted([(i,j) for i in range(21) for j in range(21)],key=lambda p:(p[0]-10)**2+(p[1]-10)**2):
        cx=yl[0]+hx+(yh[0]-yl[0]-2*hx)*i/20;cy=yl[1]+hy+(yh[1]-yl[1]-2*hy)*j/20
        lo=(cx-hx,cy-hy,yh[2]);hi=(cx+hx,cy+hy,yh[2]+s[2])
        if not any(all(min(hi[k],b[k])-max(lo[k],a[k])>1e-3 for k in range(3)) for a,b in ob):return cx,cy,yh[2]
"""
STEM = """import re
def stem(n):return re.sub(r'[_.-]?\\d+$','',n.rsplit('/',1)[-1])
"""


def blender_script(task):
    s, c = task["spec"], task["class"]
    q = json.dumps
    if c == "move":
        return PRE + ON_TOP + f"d=Vector({tuple(s['delta'])})\nfor o in on_top(O[{q(s['target'])}]):o.location+=d\n"
    if c == "retarget":
        return PRE + FREE + f"x=O[{q(s['target'])}];l,h=bb(x)\ncx,cy,z=free_on(O[{q(s['support'])}],[h[i]-l[i] for i in range(3)],x)\nx.location+=Vector((cx-(l[0]+h[0])/2,cy-(l[1]+h[1])/2,z-l[2]))\n"
    if c == "resize":
        return PRE + f"o=O[{q(s['target'])}];l,h=bb(o)\no.scale.z*={s['height']}/(h[2]-l[2])\nl2,_=bb(o);o.location.z+=l[2]-l2[2]\n"
    if c == "replace":
        t = s["target"]
        mesh = f"next(m for m in bpy.data.meshes if m.get('part_path')=={q(s['part'])})"
        if "base" in s:
            place = f"l,h=bb(n);n.location+=Vector(({s['base'][0]}-(l[0]+h[0])/2,{s['base'][1]}-(l[1]+h[1])/2,{s['base'][2]}-l[2]))\n"
        else:
            place = ""
        return PRE + (
            f"o=O[{q(t)}];loc=o.location.copy();rot=o.rotation_quaternion.copy();cs=list(o.users_collection)\nbpy.data.objects.remove(o)\n"
            f"n=O.new({q(t)},{mesh});n.location=loc;n['graph_path']={q(t)}\nfor c in cs:c.objects.link(n)\n" + place
        )
    if c in ("bulk", "conditional"):
        cond = f" and bb(o)[0][2]>{s['zmin']}" if c == "conditional" else ""
        return PRE + STEM + (
            f"m=bpy.data.materials.get({q(s['material'])}) or bpy.data.materials.new({q(s['material'])})\n"
            f"for o in O:\n    p=o.get('graph_path',o.name)\n    if o.type=='MESH' and p.startswith({q(s['scope'] + '/')}) and stem(p)=={q(s['stem'])}{cond}:\n        if not o.material_slots:o.data.materials.append(None)\n        o.material_slots[0].link='OBJECT';o.material_slots[0].material=m\n"
        )
    if c == "add" and "copy_of" in s:
        room = s["path"].rsplit("/", 1)[0]
        return PRE + FREE + (
            f"src=O[{q(s['copy_of'])}];n=src.copy();n.name={q(s['path'])};n['graph_path']={q(s['path'])}\n"
            f"bpy.data.collections[{q(room)}].objects.link(n);l,h=bb(src)\n"
            f"cx,cy,z=free_on(O[{q(s['support'])}],[h[i]-l[i] for i in range(3)],None)\n"
            f"n.location+=Vector((cx-(l[0]+h[0])/2,cy-(l[1]+h[1])/2,z-l[2]))\n"
        )
    if c == "add":
        room = s["path"].rsplit("/", 1)[0]
        return PRE + FREE + (
            f"me=next(m for m in bpy.data.meshes if m.get('part_path')=={q(s['part'])});v=[x.co for x in me.vertices]\n"
            f"l=[min(p[i] for p in v) for i in range(3)];h=[max(p[i] for p in v) for i in range(3)]\n"
            f"cx,cy,z=free_on(O[{q(s['support'])}],[h[i]-l[i] for i in range(3)],None)\n"
            f"n=O.new({q(s['path'])},me);n['graph_path']={q(s['path'])};bpy.data.collections[{q(room)}].objects.link(n)\n"
            f"n.location=(cx-(l[0]+h[0])/2,cy-(l[1]+h[1])/2,z-l[2])\n"
        )
    return PRE + ON_TOP + f"for o in on_top(O[{q(s['target'])}]):bpy.data.objects.remove(o)\n"


SAVE = "bpy.ops.wm.save_mainfile()\nprint('ok')\n"

# ----------------------------------------------------------------------------------------


def main():
    d = sys.argv[1]
    tasks = json.load(open(os.path.join(d, "tasks.json")))
    worlds = {}
    wtext = {}
    wtok = {}
    for t in tasks:
        if t["world"] not in worlds:
            p = os.path.join(d, "worlds", t["world"] + ".json")
            wtext[t["world"]] = open(p).read()
            worlds[t["world"]] = json.loads(wtext[t["world"]])
            wtok[t["world"]] = tok(wtext[t["world"]])
    rows = []
    blender_py = arg("--blender")
    bres = {}
    if blender_py:
        for w in worlds:
            blend = os.path.join(d, "blend", w + ".blend")
            os.makedirs(os.path.dirname(blend), exist_ok=True)
            if not os.path.exists(blend):
                exporter = os.path.join(HERE, "export_blend_fast.py")
                subprocess.run([blender_py, exporter, os.path.join(d, "worlds", w + ".json"), blend], check=True, cwd=os.path.dirname(blend), capture_output=True)
            jobs = [{"id": t["id"], "script": blender_script(t)} for t in tasks if t["world"] == w]
            jp = os.path.join(d, "blend", w + "_jobs.json")
            json.dump(jobs, open(jp, "w"))
            outdir = os.path.join(d, "blend", "out")
            r = subprocess.run([blender_py, os.path.join(HERE, "blend_runner.py"), blend, jp, outdir], cwd=os.path.dirname(blend), capture_output=True, text=True)
            if r.returncode != 0:
                print(r.stdout[-2000:], r.stderr[-2000:])
                raise SystemExit("blender runner failed")
            times = json.load(open(os.path.join(outdir, "_times.json")))
            for t in tasks:
                if t["world"] == w:
                    bres[t["id"]] = (json.load(open(os.path.join(outdir, t["id"] + ".json"))), times[t["id"]])
    for t in tasks:
        base = worlds[t["world"]]
        r = {"id": t["id"], "class": t["class"], "world": t["world"], "things": t["things"]}
        # ours
        ours_after = json.load(open(os.path.join(d, "ours", t["id"] + ".json")))
        ok, why = truth.check(t, base, ours_after, 1e-9)
        ti, to = tok(t["ours"]["input"]), tok(t["ours"]["reply"])
        r["ours"] = {"ok": ok and t["ours"]["ok"], "why": why, "in": ti, "out": to, "calls": t["ours"].get("calls", 1)}
        # json whole file
        try:
            jw = json_edit(t, base)
            ok, why = truth.check(t, base, jw, 1e-9)
        except (TypeError, KeyError, StopIteration) as e:  # e.g. no free spot found
            jw, ok, why = copy.deepcopy(base), False, f"reference solution failed: {e!r}"
        wtxt = json.dumps(jw, separators=(",", ":"))
        r["json_whole"] = {"ok": ok, "why": why, "in": tok(wtxt), "out": wtok[t["world"]], "calls": 2}
        # json patch
        ops = json_patch(base, jw)
        jp = apply_patch(base, ops)
        ok2, why2 = truth.check(t, base, jp, 1e-9)
        ok, why = (ok2, why2) if r["json_whole"]["ok"] or ops else (False, r["json_whole"]["why"])
        r["json_patch"] = {"ok": ok, "why": why, "in": tok(json.dumps(ops, separators=(",", ":"))), "out": wtok[t["world"]], "calls": 2}
        # blender
        sc = blender_script(t) + SAVE
        if t["id"] in bres:
            after, (secs, err) = bres[t["id"]]
            ok, why = truth.check(t, base, after, 1e-4)
            if err:
                ok, why = False, err
            r["blender"] = {"ok": ok, "why": why, "in": tok(sc), "out": tok("ok\n"), "calls": 1, "s": secs}
        else:
            r["blender"] = {"ok": None, "why": "not run", "in": tok(sc), "out": tok("ok\n"), "calls": 1}
        rows.append(r)
    out = arg("--results", os.path.join(HERE, "results"))
    os.makedirs(out, exist_ok=True)
    json.dump(rows, open(os.path.join(out, "edit_suite.json"), "w"), indent=0)
    report(rows, out)
    briefs(tasks, arg("--briefs", os.path.join(HERE, "briefs")))


IFACES = ["ours", "blender", "json_whole", "json_patch"]


def report(rows, out):
    L = []
    L.append("# Edit suite results (reference solutions)\n")
    L.append("Tokens: o200k_base (cl100k_base in edit_suite.json). `in` = what the agent sends, `out` = what it reads. Reference solutions are scripted minima, not agent runs.\n")
    L.append("| interface | tasks | truth ok | median in | median out | median in+out | calls |")
    L.append("|---|---:|---:|---:|---:|---:|---:|")
    for i in IFACES:
        rs = [r[i] for r in rows if r[i]["ok"] is not None]
        if not rs:
            continue
        tot = sorted(x["in"]["o200k_base"] + x["out"]["o200k_base"] for x in rs)
        ins = sorted(x["in"]["o200k_base"] for x in rs)
        outs = sorted(x["out"]["o200k_base"] for x in rs)
        L.append(f"| {i} | {len(rs)} | {sum(1 for x in rs if x['ok'])} | {ins[len(ins)//2]} | {outs[len(outs)//2]} | {tot[len(tot)//2]} | {rs[0]['calls']} |")
    L.append("\nMedian in+out tokens per task class and world size (o200k), and ratio to ours:\n")
    L.append("| class | things | ours | blender (x) | json_patch (x) | json_whole (x) |")
    L.append("|---|---:|---:|---:|---:|---:|")
    g = defaultdict(list)
    for r in rows:
        g[(r["class"], r["things"])].append(r)
    for (c, n), rs in sorted(g.items()):
        def med(i):
            v = sorted(x[i]["in"]["o200k_base"] + x[i]["out"]["o200k_base"] for x in rs)
            return v[len(v) // 2]
        o = med("ours")
        L.append(f"| {c} | {n} | {o} | {med('blender')} ({med('blender')/o:.1f}) | {med('json_patch')} ({med('json_patch')/o:.0f}) | {med('json_whole')} ({med('json_whole')/o:.0f}) |")
    fails = [(r["id"], i, r[i]["why"]) for r in rows for i in IFACES if r[i]["ok"] is False]
    L.append(f"\nTruth failures: {len(fails)}")
    for f in fails[:40]:
        L.append(f"- {f[0]} {f[1]}: {f[2]}")
    open(os.path.join(out, "edit_suite.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


def briefs(tasks, out):
    os.makedirs(out, exist_ok=True)
    head = {
        "ours": "You edit the world with the `world` tool (statements; see `forma-world spec` / docs/world/lang.md reference card). Use as few calls and tokens as you can.",
        "blender": "You edit the world in Blender through a Python tool (bpy). Objects are named by their full path. Save the file when done. Use as few calls and tokens as you can.",
        "json": "You edit the world as a JSON scene file (schema forma.graph-export/1: nodes with path, part, position (base centre, m), rotation_xyzw, scale, material; library parts carry box_min/box_max). Edit the file in place. Use as few calls and tokens as you can.",
    }
    for k, h in head.items():
        lines = [f"# Edit tasks for real agents — interface: {k}", "", h, "", "Each task starts from a fresh copy of its world. The world file is named after `world`.", ""]
        for t in tasks:
            lines.append(f"## {t['id']} ({t['class']}, world {t['world']}, {t['things']} things)")
            lines.append(t["brief"])
            lines.append("")
        open(os.path.join(out, f"edit_tasks_{k}.md"), "w").write("\n".join(lines))


if __name__ == "__main__":
    main()
