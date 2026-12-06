"""`ask propose` on the verifier's defective worlds; every visible candidate is stated on the
same world (must hold) and on its clean twin (the same world before the defects were planted).

Classes per candidate:
  false            does not hold on the world it was proposed on (FAIL or unknown)
  encodes_defect   holds on the defective world, FAILS on the clean twin (a defect learned as intent)
  missing_in_clean holds on the defective world, its subject does not exist in the twin
                   (a planted duplicate / moved thing): also a defect learned as intent
  trivial          holds on both, but every named path is building structure (floor, wall,
                   ceiling, door, shelf board, post) or the claim is a count of 1 — true but useless
  holds_both       holds on both
Also: does the candidate name a planted defect's path (touches_defect)?

usage: propose_places.py PLACES_DIR STYLE EXPECT_BENCH_BIN OUT.json
"""
import collections
import glob
import json
import os
import re
import subprocess
import sys

STRUCT = re.compile(r"(^|/)(Floor|Wall\.\d+|Ceiling|Door\.\d+|door_\d+|Board\.\d+|Post\.\d+|Pillar|Frame)$")


def ask(binary, world, stmts):
    r = subprocess.run([binary, "foreign", world, "/dev/null"], capture_output=True, text=True,
                       env={**os.environ, "FOREIGN_Q": ";".join(stmts)}, check=True)
    return r.stdout


def verdicts(out):
    v = []
    for ln in out.splitlines():
        m = re.match(r"\s*e\d+ (.*): (holds|FAIL|unknown)", ln)
        if m:
            v.append(m.group(2))
    return v


def main():
    d, style, binary, out = sys.argv[1:5]
    rows = []
    for wf in sorted(glob.glob(os.path.join(d, style, "*_s[0-9]*.json"))):
        if wf.endswith(".truth.json") or "_s199" in wf or "_s399" in wf:
            continue
        b = os.path.basename(wf)[:-5]
        twin = os.path.join(d, style + "_twins", b + ".clean.json")
        truth = json.load(open(wf[:-5] + ".truth.json"))
        defect_paths = {p for x in truth["defects"] for p in x["paths"]}
        txt = ask(binary, wf, ["ask propose n=400 budget=4000"])
        cands = []
        for ln in txt.splitlines():
            m = re.match(r"\s*(\d+) expect (.*?)\s+\((.*); conf ([0-9.]+)\)\s*$", ln)
            if m:
                cands.append({"n": int(m.group(1)), "claim": m.group(2), "why": m.group(3), "conf": float(m.group(4))})
        hidden = re.search(r"\.\.\.(\d+) more lines", txt)
        on_def = verdicts(ask(binary, wf, ["world expect " + c["claim"] for c in cands]))
        on_clean = verdicts(ask(binary, twin, ["world expect " + c["claim"] for c in cands]))
        assert len(on_def) == len(cands) == len(on_clean), (wf, len(on_def), len(cands), len(on_clean))
        for c, a, k in zip(cands, on_def, on_clean):
            words = [w.strip("*") for w in c["claim"].split()]
            paths = [w for w in words if "/" in w]
            c["family"] = " ".join(w for w in c["claim"].split() if "/" not in w and not re.match(r"^[0-9.]", w))[:24]
            c["touches_defect"] = any(p == q or q.endswith("/" + p) for p in paths for q in defect_paths)
            c["on_defective"], c["on_clean"] = a, k
            trivial = (paths and all(STRUCT.search(p) for p in paths)) or re.search(r" has 1 ", c["claim"] + " ")
            if a != "holds":
                c["cls"] = "false"
            elif k == "FAIL":
                c["cls"] = "encodes_defect"
            elif k == "unknown":
                c["cls"] = "missing_in_clean"
            elif trivial:
                c["cls"] = "trivial"
            else:
                c["cls"] = "holds_both"
        rows.append({"world": b, "size": truth["size"], "hidden": int(hidden.group(1)) if hidden else 0, "cands": cands})
        cnt = collections.Counter(c["cls"] for c in cands)
        print(b, len(cands), "hidden", rows[-1]["hidden"], dict(cnt), flush=True)
    json.dump(rows, open(out, "w"))
    allc = [c for r in rows for c in r["cands"]]
    print("\nTOTAL", len(allc), dict(collections.Counter(c["cls"] for c in allc)))
    td = [c for c in allc if c["touches_defect"]]
    print("touching a defect path:", len(td), dict(collections.Counter(c["cls"] for c in td)))
    fam = collections.defaultdict(collections.Counter)
    for c in allc:
        fam[c["family"]][c["cls"]] += 1
    for f, v in sorted(fam.items(), key=lambda x: -sum(x[1].values()))[:15]:
        print("  family", repr(f), dict(v))
    rel = collections.defaultdict(lambda: [0, 0])
    for c in allc:
        if c["on_defective"] == "holds" and c["on_clean"] in ("holds", "FAIL"):
            b = min(int(c["conf"] * 10), 9) / 10
            rel[b][0] += 1
            rel[b][1] += c["on_clean"] == "holds"
    print("reliability (conf bin: n, held in clean):", {k: (v[0], round(v[1] / v[0], 3)) for k, v in sorted(rel.items())})
    for c in [c for c in allc if c["cls"] in ("encodes_defect", "missing_in_clean", "false")][:12]:
        print("   ", c["cls"], c["claim"][:150], "|", c["why"][:60])


if __name__ == "__main__":
    main()
