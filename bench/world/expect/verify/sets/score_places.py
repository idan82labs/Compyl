"""Runs the engine's four set questions (outliers, attachments, loads, entry) on the verifier's
worlds and grades every reply line against the generator's truth. Independent of the engine
except for reading its text replies.

usage: score_places.py WORLDS_DIR(style dir) EXPECT_BENCH_BIN OUT.json
Claim reading: the first word of a reply line names a thing (shortest unique path suffix), the
second its attribute; `conf c` at the end. Reply tokens are counted with tiktoken o200k_base.
"""
import glob
import json
import os
import re
import subprocess
import sys
import time

import tiktoken

ENC = tiktoken.get_encoding("o200k_base")

# my kind -> attributes that count as the right kind
ACCEPT = {
    "wrong_size": {"size", "units"},
    "mass": {"mass", "density"},
    "upside_down": {"tilt:upside"},
    "on_side": {"tilt:side"},
    "facing_away": {"facing"},
    "out_of_reach": {"reach"},
    "row_gap": {"spacing"},
    "left_room": {"room"},
    "wrong_room_type": {"roomtype"},
    "mirror": {"mirror"},
    "duplicate": {"duplicate"},
    "overloaded": {"load_over"},
    "too_big_for_door": {"cannot"},
}


def resolve(name, paths, by_last):
    name = name.strip("/")
    last = name.rsplit("/", 1)[-1]
    cands = [p for p in by_last.get(last, []) if p == name or p.endswith("/" + name)]
    return cands[0] if len(cands) == 1 else None


def attr_of(line, a):
    a = a.rstrip(":")
    if a == "tilt":
        return "tilt:upside" if "upside down" in line else "tilt:side"
    if a in ("capacity_kg", "max_top_load_kg"):
        return "load_over" if "OVER" in line else None
    if a in ("fixed_to", "hangs_from", "mounted_on", "connects"):
        return "attach"
    return a


def run(world, binary):
    t0 = time.time()
    r = subprocess.run([binary, "foreign", world, "/dev/null"], capture_output=True, text=True,
                       env={**os.environ, "FOREIGN_TRACE": "1"}, check=True)
    # FOREIGN_Q (if set) replaces the four default questions, e.g. larger budgets
    wall = time.time() - t0
    replies, cur, stats = [], None, {}
    for ln in r.stdout.splitlines():
        if ln.startswith("> "):
            cur = {"q": ln[6:] if ln.startswith("> ask ") else ln[2:], "text": []}
            replies.append(cur)
        elif ln.startswith("{") and '"calls"' in ln:
            stats = json.loads(ln)
        elif cur is not None:
            cur["text"].append(ln)
    return replies, stats, wall


def main():
    wdir, binary, out = sys.argv[1], sys.argv[2], sys.argv[3]
    rows = []
    for wf in sorted(glob.glob(os.path.join(wdir, "*.json"))):
        if wf.endswith(".truth.json"):
            continue
        truth = json.load(open(wf[:-5] + ".truth.json"))
        world = json.load(open(wf))
        paths = [n["path"] for n in world["nodes"]]
        by_last = {}
        for p in paths:
            by_last.setdefault(p.rsplit("/", 1)[-1], []).append(p)
        replies, stats, wall = run(wf, binary)
        tok = sum(len(ENC.encode("\n".join(r["text"]))) for r in replies)
        claims = []
        for r in replies:
            for ln in r["text"][2:] if r["text"] and r["text"][0].startswith("ASK") else r["text"][1:]:
                ws = ln.split()
                if len(ws) < 2:
                    continue
                if not (ws[1].endswith(":") or ws[1] == "cannot"):
                    continue
                p = resolve(ws[0], paths, by_last)
                a = attr_of(ln, ws[1])
                if a is None:
                    continue
                m = re.search(r"conf ([0-9.]+)\s*$", ln)
                conf = float(m.group(1)) if m else 1.0
                claims.append({"path": p, "name": ws[0], "attr": a, "conf": conf, "line": ln.strip(), "q": r["q"]})
        dec_paths = {}
        for dc in truth["decoys"]:
            for p in dc["paths"]:
                dec_paths[p] = dc["kind"]
            if dc.get("cont"):
                dec_paths[dc["cont"]] = dc["kind"]
        # the builder's reference rule: an over-limit load whose largest share (> 50 %) comes
        # from a thing already claimed for its mass is not claimed again
        massp = {c["path"] for c in claims if c["attr"] in ("mass", "density")}
        for c in claims:
            if c["attr"] == "load_over":
                m = re.search(r"largest share ([0-9.]+)% from (\S+)", c["line"])
                if m and float(m.group(1)) > 50 and resolve(m.group(2), paths, by_last) in massp:
                    c["suppressed"] = True
        claims = [c for c in claims if not c.get("suppressed")]
        for c in claims:
            c["res"], c["defect"] = "FP", None
            if c["path"] is None:
                c["res"] = "UNRESOLVED"
                continue
            hit = wrong = None
            for d in truth["defects"]:
                ps = set(d["paths"])
                if c["path"] in ps:
                    if c["attr"] in ACCEPT[d["kind"]]:
                        hit = d
                        break
                    wrong = wrong or d
            if hit:
                c["res"], c["defect"] = "TP", hit["id"]
            elif c["path"] in dec_paths:
                c["res"], c["defect"] = "DECOY", dec_paths[c["path"]]
            elif wrong:
                c["res"], c["defect"] = "WRONG_KIND", wrong["id"]
        rows.append({"world": truth["world"], "style": truth.get("style"), "theme": truth["theme"],
                     "size": truth["size"], "seed": truth["seed"], "things": truth["things"],
                     "defects": truth["defects"], "n_decoys": len(truth["decoys"]),
                     "claims": claims, "tokens_o200k": tok, "stats": stats, "wall_s": wall,
                     "replies": [{"q": r["q"], "text": "\n".join(r["text"])} for r in replies]})
        nc = [c for c in claims if c["conf"] >= 0.6]
        print(truth["world"], truth["things"], "defects", len(truth["defects"]), "claims>=.6", len(nc),
              {k: sum(1 for c in nc if c["res"] == k) for k in ("TP", "WRONG_KIND", "DECOY", "FP", "UNRESOLVED")},
              "tok", tok, flush=True)
    json.dump(rows, open(out, "w"))


if __name__ == "__main__":
    main()
