"""Side-by-side composer for evidence directories (e.g. B0 | B1 | engine).

  python compose.py --runs DIR_A DIR_B [DIR_C ...] --captions "B0" "B1" ["engine"] --out OUT_DIR

Each DIR is an output of render/evidence.py (sheet.jpg, strobe.jpg, clip.mp4). Writes
  OUT_DIR/sheet.jpg   contact sheets stacked vertically, one captioned band per run
  OUT_DIR/strobe.jpg  side strobes stacked vertically, captioned
  OUT_DIR/clip.mp4    videos side by side (scaled to a common height; shorter clips hold their last frame)
Missing inputs are reported and skipped, never invented. Needs Pillow and ffmpeg; no Blender.
"""
import argparse
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

BAND = 34


def font(sz):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/dejavu/DejaVuSans-Bold.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, sz)
    return ImageFont.load_default()


def stack(images, captions, width=None):
    width = width or max(im.width for im in images)
    rows = []
    for im, cap in zip(images, captions):
        if im.width != width:
            im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
        band = Image.new("RGB", (width, BAND), (24, 24, 24))
        ImageDraw.Draw(band).text((10, 6), cap, fill=(255, 255, 255), font=font(20))
        rows += [band, im]
    out = Image.new("RGB", (width, sum(r.height for r in rows)), "white")
    y = 0
    for r in rows:
        out.paste(r, (0, y))
        y += r.height
    return out


def probe_frames(path):
    r = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-count_frames", "-show_entries",
                        "stream=nb_read_frames,r_frame_rate", "-of", "csv=p=0", path], capture_output=True, text=True)
    rate, n = r.stdout.strip().split(",")
    num, den = rate.split("/")
    return int(n), float(num) / float(den)


def side_by_side_video(paths, captions, out, height=360):
    info = [probe_frames(p) for p in paths]
    fps = info[0][1]
    nmax = max(n for n, _ in info)
    inputs, filt = [], []
    for i, (p, (n, _)) in enumerate(zip(paths, info)):
        inputs += ["-i", p]
        cap = captions[i].replace(":", "\\:").replace("'", "")
        pad = nmax - n
        f = f"[{i}:v]scale=-2:{height},setsar=1"
        if pad > 0:
            f += f",tpad=stop_mode=clone:stop={pad}"
        f += (f",drawbox=x=0:y=0:w=iw:h={BAND}:color=black@0.75:t=fill,"
              f"drawtext=text='{cap}':x=10:y=7:fontsize=20:fontcolor=white[v{i}]")
        filt.append(f)
    filt.append("".join(f"[v{i}]" for i in range(len(paths))) + f"hstack=inputs={len(paths)}[out]")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", *inputs, "-filter_complex", ";".join(filt), "-map", "[out]",
           "-r", f"{fps:g}", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "28", "-preset", "veryfast", out]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        # drawtext needs an ffmpeg built with freetype; fall back to uncaptioned panels rather than fail
        filt = [f.split(",drawbox")[0] + f"[v{i}]" if "drawbox" in f else f for i, f in enumerate(filt)]
        cmd[cmd.index("-filter_complex") + 1] = ";".join(filt)
        subprocess.run(cmd, check=True)
        print("compose: ffmpeg drawtext unavailable; video panels are uncaptioned (order = --captions)", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", nargs="+", required=True)
    ap.add_argument("--captions", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--height", type=int, default=360, help="video panel height")
    a = ap.parse_args()
    caps = a.captions or [os.path.basename(os.path.normpath(r)) for r in a.runs]
    if len(caps) != len(a.runs):
        sys.exit("--captions must match --runs")
    os.makedirs(a.out, exist_ok=True)
    for name in ("sheet.jpg", "strobe.jpg"):
        have = [(Image.open(os.path.join(r, name)).convert("RGB"), c) for r, c in zip(a.runs, caps)
                if os.path.exists(os.path.join(r, name))]
        missing = [r for r in a.runs if not os.path.exists(os.path.join(r, name))]
        if missing:
            print(f"compose: {name} missing in {missing}", file=sys.stderr)
        if have:
            stack([h[0] for h in have], [h[1] for h in have]).save(os.path.join(a.out, name), quality=82)
    vids = [(os.path.join(r, "clip.mp4"), c) for r, c in zip(a.runs, caps) if os.path.exists(os.path.join(r, "clip.mp4"))]
    if len(vids) >= 1:
        side_by_side_video([v[0] for v in vids], [v[1] for v in vids], os.path.join(a.out, "clip.mp4"), a.height)
    print("compose:", a.out)


if __name__ == "__main__":
    main()
