"""Two-column summary of the edit suite: generated worlds vs worlds by another author.
usage: python two_columns.py GENERATED_edit_suite.json FOREIGN_edit_suite.json"""
import json
import sys
from collections import defaultdict

I = ["ours", "blender", "json_patch", "json_whole"]


def load(p):
    return json.load(open(p))


def med(v):
    v = sorted(v)
    return v[len(v) // 2] if v else 0


cols = {"generated": load(sys.argv[1]), "foreign": load(sys.argv[2])}
print("| class | column | tasks | ours ok | blender ok | json ok | ours | blender | json_patch | json_whole | blender/ours |")
print("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
classes = sorted({r["class"] for rows in cols.values() for r in rows})
for c in classes + ["all"]:
    for name, rows in cols.items():
        rs = [r for r in rows if c == "all" or r["class"] == c]
        tot = {i: [r[i]["in"]["o200k_base"] + r[i]["out"]["o200k_base"] for r in rs] for i in I}
        ok = {i: sum(1 for r in rs if r[i]["ok"]) for i in I}
        ratio = med([b / o for b, o in zip(tot["blender"], tot["ours"])])
        cc = f"**{c}**" if c == "all" else c
        print(f"| {cc} | {name} | {len(rs)} | {ok['ours']} | {ok['blender']} | {min(ok['json_patch'], ok['json_whole'])} | {med(tot['ours'])} | {med(tot['blender'])} | {med(tot['json_patch'])} | {med(tot['json_whole'])} | {ratio:.1f} |")
for name, rows in cols.items():
    worse = sum(1 for r in rows if r["ours"]["in"]["o200k_base"] + r["ours"]["out"]["o200k_base"] > r["blender"]["in"]["o200k_base"] + r["blender"]["out"]["o200k_base"])
    print(f"\n{name}: tasks where ours costs more tokens than the Blender script: {worse}/{len(rows)}")
