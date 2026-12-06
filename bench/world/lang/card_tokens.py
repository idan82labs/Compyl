"""Token counts of the reference card, the GBNF grammar, common and bulk statements and a
few rendered errors/replies, with tiktoken o200k_base and cl100k_base.

usage: python card_tokens.py   (reads crates/forma-world/src/lang/card.rs and tests/lang_grammar.rs)
"""
import os
import re

import tiktoken

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "crates", "forma-world")
E = {n: tiktoken.get_encoding(n) for n in ["o200k_base", "cl100k_base"]}


def raw_const(src, name):
    m = re.search(name + r': &str = r#"(.*?)"#;', src, re.S)
    return m.group(1)


def list_const(src, name):
    m = re.search(r"pub const " + name + r": \[&str; \d+\] = \[(.*?)\];", src, re.S)
    return re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(1))


card = open(os.path.join(R, "src", "lang", "card.rs")).read()
tests = open(os.path.join(R, "tests", "lang_grammar.rs")).read()
for name in ["CARD", "GBNF", "EBNF"]:
    t = raw_const(card, name)
    print(f"{name}: " + ", ".join(f"{n} {len(e.encode(t))}" for n, e in E.items()))
for lst in ["COMMON", "BULK"]:
    xs = [x.replace('\\"', '"') for x in list_const(tests, lst)]
    print(f"\n{lst} ({len(xs)} statements)\n| statement | o200k | cl100k |\n|---|---:|---:|")
    worst = {n: 0 for n in E}
    for x in xs:
        c = {n: len(e.encode(x)) for n, e in E.items()}
        for n in E:
            worst[n] = max(worst[n], c[n])
        print(f"| `{x}` | {c['o200k_base']} | {c['cl100k_base']} |")
    print(f"max: {worst}")
