"""Checks the published GBNF with XGrammar (offline): it compiles, accepts every common and
bulk statement and the card examples, and rejects a few malformed ones.

usage: python gbnf_check.py   (needs the `xgrammar` package)
"""
import os
import re

import xgrammar as xgr
from xgrammar.testing import _is_grammar_accept_string as accepts

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "crates", "forma-world")
card = open(os.path.join(R, "src", "lang", "card.rs")).read()
gbnf = re.search(r'GBNF: &str = r#+"(.*?)"#+;', card, re.S).group(1)
tests = open(os.path.join(R, "tests", "lang_grammar.rs")).read()
good = []
for name in ["COMMON", "BULK"]:
    m = re.search(r"pub const " + name + r": \[&str; \d+\] = \[(.*?)\];", tests, re.S)
    good += [x.replace('\\"', '"') for x in re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(1))]
good += [
    "set table height=75cm; put cup on table",
    "@r41 set table height=75cm\nput cup on table budget=200",
    "fasten lid to box with 4 x M4 on corners",
    "mate rod.small_end to piston.pin hinge range=-40..40deg",
    "set parts in kitchen where mass>1kg and floating role=static",
    "make kitchen/chair_5 : like kitchen/chair_1",
    "set table height=75cm # keep it",
    "set table material = oak",
    "drop chairs on table",
    "drop things above kitchen/counter",
    "set uses on shelf material=oak",
    "make garage/box : box 40x30x20cm",
    "set table pos+=(0.2,0,0)m",
    "set table pos=(1,2,0)m carry=no",
    "set kitchen/stool_3 part=chair",
    "set kitchen/stool_3 part=lib/chair",
    "confirm",
]
bad = ["set table height=75", "put cup", "mkae a : b", "set table height==75cm", "drop"]
g = xgr.Grammar.from_ebnf(gbnf, root_rule_name="root")
ok_g = [s for s in good if accepts(g, s)]
ok_b = [s for s in bad if accepts(g, s)]
print(f"GBNF compiles; accepts {len(ok_g)}/{len(good)} valid statements; accepts {len(ok_b)}/{len(bad)} malformed ones")
for s in good:
    if s not in ok_g:
        print("  rejected valid:", s)
for s in ok_b:
    print("  accepted malformed:", s)
