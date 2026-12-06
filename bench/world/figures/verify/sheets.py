"""Compose the verifier's renders into labelled JPEG sheets.

    python -I sheets.py <render_dir> <out_dir>
"""
import glob
import os
import sys

from PIL import Image, ImageDraw


def sheet(files, cols, scale, out, quality=82):
    ims = [Image.open(f).convert("RGB") for f in files]
    w, h = ims[0].size
    W, H = int(w * scale), int(h * scale)
    rows = (len(ims) + cols - 1) // cols
    s = Image.new("RGB", (W * cols, H * rows), "white")
    d = ImageDraw.Draw(s)
    for i, (f, im) in enumerate(zip(files, ims)):
        x, y = (i % cols) * W, (i // cols) * H
        s.paste(im.resize((W, H), Image.LANCZOS), (x, y))
        label = os.path.basename(f)[:-4]
        d.rectangle([x, y, x + 8 * len(label) + 8, y + 18], fill="white")
        d.text((x + 4, y + 3), label, fill="black")
    s.save(out, quality=quality)
    return os.path.getsize(out)


def main():
    src, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    g = lambda p: sorted(glob.glob(os.path.join(src, p)))
    sizes = {
        "verify_people.jpg": sheet(g("p_*.png"), 6, 0.5, os.path.join(out, "verify_people.jpg")),
        "verify_extrapolated.jpg": sheet(g("x_*.png"), 5, 0.5, os.path.join(out, "verify_extrapolated.jpg")),
        "verify_poses.jpg": sheet(g("pose_*.png"), 4, 0.6, os.path.join(out, "verify_poses.jpg")),
        "verify_closeups.jpg": sheet(g("c_*.png"), 4, 0.6, os.path.join(out, "verify_closeups.jpg")),
    }
    for k, v in sizes.items():
        print(k, v // 1024, "KiB")


if __name__ == "__main__":
    main()
