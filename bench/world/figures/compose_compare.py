#!/usr/bin/env python3
"""Lay out labelled comparison sheets from render panels (Pillow).

    python3 -I compose_compare.py beforeafter <before_dir> <after_dir> <labels.tsv> <tag> <out.png>
    python3 -I compose_compare.py grid <dir> <labels.tsv> <tag> <views,comma,separated> <out.png>
    python3 -I compose_compare.py twelve <dir> <out.png>

beforeafter: one row per person (`<tag>_NN_front/side.png` in both dirs), before front, after
front, before side, after side, with the label from the TSV's second column.
grid: one row per person, the listed views side by side.
twelve: the twelve-person comparison, one row per person: front, side, walk, seated, smile.
"""
import os
import sys

from PIL import Image, ImageDraw


def sheet(rows, out, cell=None):
    """rows: list of (label, [paths or None]); cells scaled to the first image's size."""
    first = next(p for _, ps in rows for p in ps if p and os.path.exists(p))
    w, h = cell or Image.open(first).size
    n = max(len(ps) for _, ps in rows)
    s = Image.new("RGB", (w * n, h * len(rows)), (255, 255, 255))
    for r, (lab, ps) in enumerate(rows):
        for c, p in enumerate(ps):
            if p and os.path.exists(p):
                im = Image.open(p).convert("RGB")
                if im.size != (w, h):
                    im.thumbnail((w, h))
                s.paste(im, (c * w, r * h))
        ImageDraw.Draw(s).rectangle([0, r * h, 8 + 6 * len(lab), r * h + 14], fill=(255, 255, 255))
        ImageDraw.Draw(s).text((4, r * h + 2), lab, fill=(0, 0, 0))
    s.save(out)
    print(out, s.size)


def labels(tsv):
    return [l.rstrip("\n").split("\t")[1] for l in open(tsv) if l.strip()]


def main():
    mode = sys.argv[1]
    if mode == "beforeafter":
        b, a, tsv, tag, out = sys.argv[2:7]
        rows = []
        for i, lab in enumerate(labels(tsv)):
            f = lambda d, v: os.path.join(d, f"{tag}_{i:02}_{v}.png")
            rows.append((f"{lab} | before front, after front, before side, after side",
                         [f(b, "front"), f(a, "front"), f(b, "side"), f(a, "side")]))
        sheet(rows, out)
    elif mode == "grid":
        d, tsv, tag, views, out = sys.argv[2:7]
        rows = [(lab, [os.path.join(d, f"{tag}_{i:02}_{v}.png") for v in views.split(",")])
                for i, lab in enumerate(labels(tsv))]
        sheet(rows, out)
    else:
        d, out = sys.argv[2:4]
        names = [l.strip() for l in open(os.path.join(d, "twelve.txt")) if l.strip()]
        rows = [(n, [os.path.join(d, f"twelve_{k:02}_{v}.png") for v in ("front", "side", "walk", "seated", "smile")])
                for k, n in enumerate(names)]
        sheet(rows, out, cell=(600, 1200))


if __name__ == "__main__":
    main()
