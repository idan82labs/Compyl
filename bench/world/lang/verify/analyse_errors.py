"""Classifies the verifier's broken-statement corpus results (tests/lang_verify_harness.rs
output) and counts reply tokens with tiktoken o200k_base.

Outcomes per case:
  fixed           error with try:, resent verbatim, applied, same hash as the intended statement
  accepted        the broken text itself applied and equals the intended statement
  wrong_fix       error with try:, resent, applied, hash differs from intended (or intent was
                  not inferable and the fix changed the world): a confident wrong fix
  fix_fails       try: offered but the resend is refused
  no_fix          error without try: although an intent existed
  correct_refusal intent not inferable; error; no applied change from the reply
  silent_other    the broken text applied and did something other than intended (or anything,
                  when no intent was inferable)
usage: python analyse_errors.py <c_errors.jsonl> <c_errors.out.jsonl>
"""
import json, sys
from collections import Counter, defaultdict
import tiktoken

enc = tiktoken.get_encoding("o200k_base")
jobs = {json.loads(l)["id"]: json.loads(l) for l in open(sys.argv[1])}
res = [json.loads(l) for l in open(sys.argv[2])]
by = defaultdict(Counter)
toks = []
examples = defaultdict(list)
for r in res:
    j = jobs[r["id"]]
    cls = j["class"]
    intended = j.get("intended")
    ih = r.get("intended_hash")
    if intended and not r.get("intended_ok"):
        by[cls]["bad_intended"] += 1
        examples["bad_intended"].append((j["text"], intended, r.get("intended_reply", "")[:200]))
        continue
    first = r["reply"].strip().splitlines()[0] if r["reply"].strip() else ""
    toks.append(len(enc.encode(first)))
    if r["ok"]:
        if r["changed"] and intended and r["hash"] == ih:
            o = "accepted"
        elif cls == "stale" and not intended:
            o = "guard_passed"   # a stale-looking patch applied
        else:
            o = "silent_other"
    elif "try" in r:
        if not r["try_ok"]:
            o = "fix_fails"
        elif intended and r["try_hash"] == ih:
            o = "fixed"
        elif intended:
            o = "wrong_fix"
        elif r["try_hash"] == r["hash"]:
            o = "correct_refusal"   # the fix changes nothing (e.g. a no-op)
        else:
            o = "guess_fix"         # intent not inferable, yet the fix changes the world
    else:
        o = "no_fix" if intended else "correct_refusal"
    by[cls][o] += 1
    examples[o].append((cls, j["text"], first[:160], r.get("resend", "")))
tot = Counter()
for c in by:
    tot.update(by[c])
order = ["fixed", "accepted", "wrong_fix", "guess_fix", "fix_fails", "no_fix", "correct_refusal", "silent_other", "guard_passed", "bad_intended"]
print("| class | n | " + " | ".join(order) + " |")
print("|---|---:|" + "---:|" * len(order))
for c in sorted(by):
    n = sum(by[c].values())
    print(f"| {c} | {n} | " + " | ".join(str(by[c][o]) for o in order) + " |")
n = sum(tot.values())
print(f"| **total** | {n} | " + " | ".join(str(tot[o]) for o in order) + " |")
inferable = sum(1 for r in res if jobs[r["id"]].get("intended"))
print(f"\nwith inferable intent: {inferable}; fixed+accepted: {tot['fixed'] + tot['accepted']}")
toks.sort()
print(f"first error line tokens (o200k): median {toks[len(toks)//2]}, p90 {toks[int(len(toks)*0.9)]}, max {toks[-1]}; over 60: {sum(t > 60 for t in toks)}")
for o in ["wrong_fix", "guess_fix", "silent_other", "fix_fails", "guard_passed", "bad_intended", "no_fix"]:
    print(f"\n## {o} ({len(examples[o])})")
    seen = set()
    for e in examples[o]:
        print("  ", " || ".join(str(x) for x in e))
