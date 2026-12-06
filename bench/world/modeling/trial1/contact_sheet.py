"""Contact sheet: trial-zero entrants next to the trial-one dry run (plain Pillow, no Blender).

usage: python3 contact_sheet.py OUT.jpg TRIAL0_HERO_PAIR.jpg CAPTION=IMAGE[@full] [...]
The trial-zero pair is shown as published; each trial-one image gets a caption underneath and
is centre-cropped to 75 % (the trial-zero panels show the same rig's object 1.34x larger, as a
960x540 centre crop of a 1280x720 frame would; inferred from the object sizes, not documented).
`@full` keeps an image whole (a tall object that the crop would cut).
"""
import sys

from PIL import Image, ImageDraw, ImageFont

W = 1920


def fit(im, w):
    return im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)


def font(size):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            pass
    return ImageFont.load_default()


def main():
    out, pair, rest = sys.argv[1], sys.argv[2], sys.argv[3:]
    f = font(26)
    top = fit(Image.open(pair).convert("RGB"), W)
    cells = []
    for item in rest:
        cap, path = item.split("=", 1)
        full = path.endswith("@full")
        im = Image.open(path.removesuffix("@full")).convert("RGB")
        if not full:
            w, h = im.size
            im = im.crop((w // 8, h // 8, w - w // 8, h - h // 8))
        cells.append((cap, im))
    cw = W // max(1, len(cells))
    row = [fit(im, cw) for _, im in cells]
    rh = max(im.height for im in row) if row else 0
    head = 44
    sheet = Image.new("RGB", (W, head + top.height + head + rh + head), (24, 24, 24))
    d = ImageDraw.Draw(sheet)
    d.text((16, 8), "trial zero (published): A ours/pot.fp | B Blender Python", fill=(230, 230, 230), font=f)
    sheet.paste(top, (0, head))
    y = head + top.height
    d.text((16, y + 8), "trial one dry run: kernel-built, shot through the product (Cycles finals, raster preview)", fill=(230, 230, 230), font=f)
    y += head
    for i, ((cap, _), im) in enumerate(zip(cells, row)):
        sheet.paste(im, (i * cw, y))
        d.text((i * cw + 12, y + rh + 8), cap, fill=(230, 230, 230), font=font(22))
    sheet.save(out, quality=90)


if __name__ == "__main__":
    main()
