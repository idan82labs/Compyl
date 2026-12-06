"""Round-2 fresh edit benchmark: grades and counts three arms on the verifier's tasks.
  ours         the verifier's card statements, every call counted (CONFIRM -> confirm, error
               -> resend the try once); graded by the builder's truth.py on the engine export.
  blender      verifier's tight Blender Python (tight_baselines.blender_tight), one call,
               run on the same worlds exported to .blend, graded by truth.py on the dump.
  json_grep    grep-reading JSON agent (tight_baselines.json_grep_out + RFC 6902 patch).
Tokens: tiktoken o200k_base; every call's text sent and reply read. One-time session costs
(the card for ours, a naming brief for Blender, a schema line for JSON) reported apart.
usage: python r2_bench.py R2BENCH_DIR BLEND_DIR BLENDER_PY OUT_DIR"""
import json, os, subprocess, sys
from collections import defaultdict
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import truth, edit_suite as es, tight_baselines as tb  # noqa: E402
import tiktoken
enc = tiktoken.get_encoding("o200k_base")
tk = lambda s: len(enc.encode(s, disallowed_special=()))
D, B, PY, OUT = sys.argv[1:5]
os.makedirs(OUT, exist_ok=True)
tasks = json.load(open(os.path.join(D, "tasks.json")))
calls = {c["id"]: c for c in json.load(open(os.path.join(D, "ours_calls.json")))}
worlds = {w: json.load(open(os.path.join(D, "worlds", w + ".json"))) for w in {t["world"] for t in tasks}}
res = {}
for w in worlds:
    jobs = [{"id": t["id"], "script": tb.blender_tight(t)} for t in tasks if t["world"] == w]
    jp = os.path.join(OUT, w + "_jobs.json"); json.dump(jobs, open(jp, "w"))
    od = os.path.join(OUT, "bl_out")
    rr = subprocess.run([PY, os.path.join(HERE, "..", "blend_runner.py"), os.path.join(B, w + ".blend"), jp, od], cwd=OUT, capture_output=True, text=True)
    if rr.returncode:
        print(rr.stderr[-2000:]); raise SystemExit("runner failed")
    times = json.load(open(os.path.join(od, "_times.json")))
    for t in tasks:
        if t["world"] == w:
            ok, why = truth.check(t, worlds[w], json.load(open(os.path.join(od, t["id"] + ".json"))), 1e-4)
            res[t["id"]] = (ok and not times[t["id"]][1], times[t["id"]][1] or why)
rows = []
for t in tasks:
    w = worlds[t["world"]]
    c = calls[t["id"]]
    after = json.load(open(os.path.join(D, "ours", t["id"] + ".json")))
    ok, why = truth.check(t, w, after, 1e-9)
    otok = sum(tk(x["sent"]) + tk(x["reply"]) for x in c["calls"])
    jw = es.json_edit(t, w); ops = es.json_patch(w, jw); gout, reads = tb.json_grep_out(t, w)
    rows.append({"id": t["id"], "class": t["class"], "world": t["world"], "things": t["things"],
                 "ours_ok": ok and c["ok"], "ours_why": why, "ours_tok": otok, "ours_calls": len(c["calls"]),
                 "ours_confirms": sum(1 for x in c["calls"] if x["sent"] == "confirm"),
                 "bl_ok": res[t["id"]][0], "bl_why": res[t["id"]][1], "bl_tok": tk(tb.blender_tight(t) + tb.SAVE + "print('ok')\n") + tk("ok\n"), "bl_calls": 1,
                 "js_ok": truth.check(t, w, es.apply_patch(w, ops), 1e-9)[0], "js_tok": tk(json.dumps(ops, separators=(",", ":"))) + 12 * reads + gout, "js_calls": reads + 1})
json.dump(rows, open(os.path.join(OUT, "r2_bench.json"), "w"), indent=0)
med = lambda v: sorted(v)[len(v) // 2] if v else 0
L = ["| class | world (things) | ours ok | ours tokens | ours calls (confirms) | Blender ok | Blender tokens | × ours | JSON-grep tokens | JSON calls |", "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
g = defaultdict(list)
for r in rows: g[(r["class"], r["world"])].append(r)
for (c, w), rs in sorted(g.items()):
    o, b = med([r["ours_tok"] for r in rs]), med([r["bl_tok"] for r in rs])
    L.append(f"| {c} | {w} ({rs[0]['things']}) | {sum(r['ours_ok'] for r in rs)}/{len(rs)} | {o} | {sum(r['ours_calls'] for r in rs) / len(rs):.2f} ({sum(r['ours_confirms'] for r in rs)}) | {sum(r['bl_ok'] for r in rs)}/{len(rs)} | {b} | {b / o:.1f} | {med([r['js_tok'] for r in rs])} | {med([r['js_calls'] for r in rs])} |")
okb = [r for r in rows if r["ours_ok"] and r["bl_ok"]]
L.append(f"\nall {len(rows)} tasks: ours truth {sum(r['ours_ok'] for r in rows)}, Blender {sum(r['bl_ok'] for r in rows)}, JSON {sum(r['js_ok'] for r in rows)}")
L.append(f"median tokens: ours {med([r['ours_tok'] for r in rows])}, Blender {med([r['bl_tok'] for r in rows])}, JSON-grep {med([r['js_tok'] for r in rows])}")
L.append(f"calls: ours mean {sum(r['ours_calls'] for r in rows) / len(rows):.2f} (tasks with >1 call: {sum(r['ours_calls'] > 1 for r in rows)}; confirms {sum(r['ours_confirms'] for r in rows)}), Blender 1, JSON mean {sum(r['js_calls'] for r in rows) / len(rows):.2f}")
L.append(f"tasks where ours costs more tokens than Blender (both correct): {sum(r['ours_tok'] > r['bl_tok'] for r in okb)}/{len(okb)}; median per-task Blender/ours {med([r['bl_tok'] / r['ours_tok'] for r in okb]):.2f}")
card = tk(open(os.path.join(HERE, "..", "..", "..", "..", "crates", "forma-world", "src", "lang", "card.rs")).read().split('pub const CARD: &str = r#"')[1].split('"#;')[0])
L.append(f"one-time session cost: card {card} o200k tokens (ours); Blender/JSON need only a naming/schema line (~40-60)")
L.append("\nfailures:")
for r in rows:
    if not r["ours_ok"]: L.append(f"- ours {r['id']} {r['class']}: {r['ours_why']} | {[x['sent'] + ' => ' + x['reply'].splitlines()[0][:100] for x in calls[r['id']]['calls']]}")
    if not r["bl_ok"]: L.append(f"- blender {r['id']} {r['class']}: {r['bl_why']}")
open(os.path.join(OUT, "r2_bench.md"), "w").write("\n".join(L) + "\n"); print("\n".join(L))
