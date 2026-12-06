"""Round-2 classifier (r2_errors.jsonl results). Outcomes:
 fixed: error + `try:`, resent verbatim (confirmed if asked) = intended hash
 accepted: the text applied first time = intended hash
 stalled_ok: the text got a CONFIRM dry run whose confirmation = intended hash (friction: +1 call)
 wrong_fix: `try:` resent and applied, != intended (or intent not inferable and it changed the world)
 silent_other: the text applied and != intended (or applied at all when intent not inferable)
 destructive_applied: a destructive text applied without a dry run
 fix_refused / no_fix / correct_refusal / suggest_only
usage: python analyse_r2.py jobs.jsonl out.jsonl"""
import json, sys
from collections import Counter, defaultdict
import tiktoken
enc = tiktoken.get_encoding("o200k_base")
jobs = {json.loads(l)["id"]: json.loads(l) for l in open(sys.argv[1])}
res = [json.loads(l) for l in open(sys.argv[2])]
by = defaultdict(Counter); ex = defaultdict(list); toks = []; friction = Counter()
for r in res:
    j = jobs[r["id"]]; c = j["class"]; I = j.get("intended"); ih = r.get("intended_hash")
    if I and not r.get("intended_ok"):
        o = "bad_intended"
    elif r["ok"]:
        if j["destructive"] and r["changed"]: o = "destructive_applied"
        elif I and r["hash"] == ih: o = "accepted"
        elif not r["changed"] and not I: o = "correct_refusal"
        else: o = "silent_other"
    elif r["stalled"]:
        if I and r.get("confirmed_hash") == ih: o = "stalled_ok"
        elif I: o = "stalled_other"
        else: o = "correct_refusal"   # destructive -> dry run first
    elif "try" in r:
        if not r["try_ok"]: o = "fix_refused"
        elif I and r["try_hash"] == ih: o = "fixed"
        elif I: o = "wrong_fix"          # applied, not what was meant (also a no-op fix)
        elif r["try_hash"] == r["base_hash"]: o = "correct_refusal"
        else: o = "wrong_fix"
    elif "suggest" in r:
        o = "suggest_only"
    else:
        o = "no_fix" if I else "correct_refusal"
    if I:
        friction[r.get("intended_confirms", 0)] += 1
    by[c][o] += 1; ex[o].append((c, j["text"], r["reply"].strip().splitlines()[0][:170], r.get("try", "")))
    if r["reply"].strip(): toks.append(len(enc.encode(r["reply"].strip().splitlines()[0])))
order = ["fixed", "accepted", "stalled_ok", "wrong_fix", "silent_other", "destructive_applied", "stalled_other", "fix_refused", "no_fix", "suggest_only", "correct_refusal", "bad_intended"]
print("| class | n | " + " | ".join(order) + " |\n|---|---:|" + "---:|" * len(order))
tot = Counter()
for c in sorted(by):
    tot.update(by[c]); print(f"| {c} | {sum(by[c].values())} | " + " | ".join(str(by[c][o]) for o in order) + " |")
print(f"| **total** | {sum(tot.values())} | " + " | ".join(str(tot[o]) for o in order) + " |")
inf = sum(1 for r in res if jobs[r["id"]].get("intended") and r.get("intended_ok"))
print(f"\nwith inferable intent (valid intended): {inf}; fixed+accepted+stalled_ok: {tot['fixed'] + tot['accepted'] + tot['stalled_ok']}")
print(f"intended statements needing a confirm (extra call): {dict(friction)}")
toks.sort(); print(f"first reply line o200k: median {toks[len(toks)//2]}, max {toks[-1]}")
for o in ["wrong_fix", "silent_other", "destructive_applied", "stalled_other", "fix_refused", "no_fix", "suggest_only", "bad_intended"]:
    print(f"\n## {o} ({len(ex[o])})")
    for e in ex[o]: print("  ", " || ".join(e))
