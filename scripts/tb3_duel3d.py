#!/usr/bin/env python3
"""Two runs drawn in 3D by `ros2/tb3_render3d.py`, side by side: Nav2's
and the brain's among the same people, the robot's trail, its contacts.

    python3.12 scripts/ros2/tb3_render3d.py NAV2.jsonl F_NAV2 --clock BRAIN.jsonl
    python3.12 scripts/ros2/tb3_render3d.py BRAIN.jsonl F_BRAIN --clock NAV2.jsonl
    python3 scripts/tb3_duel3d.py OUT.mp4 F_NAV2 F_BRAIN
        [--labels "Nav2 (as it ships)" "this brain"] [--note "..."] [--fps 30]
"""

import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from showreel import BOLD, FONT, H, W  # noqa: E402

PANEL_W = 620
BG = (16, 20, 24)
TEXT, DIM = (230, 235, 240), (154, 165, 177)
NAV2, OURS = (239, 138, 154), (126, 224, 192)
TRAIL, TOUCH = (242, 115, 0), (230, 13, 38)


def panel(dir_, i, info):
    img = Image.open(os.path.join(dir_, f"{i:05d}.png")).convert("RGB")
    k = PANEL_W / img.width
    img = img.resize((PANEL_W, round(img.height * k)), Image.LANCZOS)
    d = ImageDraw.Draw(img)
    trail = [(u * k, v * k) for u, v in info["trail"]]
    if len(trail) > 1:
        d.line(trail, fill=TRAIL, width=3, joint="curve")
    if info["ring"]:
        d.line([(u * k, v * k) for u, v in info["ring"]], fill=TOUCH, width=4)
    return img


def main(argv):
    out, left, right = argv[1], argv[2], argv[3]
    labels = (argv[argv.index("--labels") + 1], argv[argv.index("--labels") + 2]) if "--labels" in argv \
        else ("Nav2 (as it ships)", "this brain")
    note = argv[argv.index("--note") + 1] if "--note" in argv else ""
    fps = argv[argv.index("--fps") + 1] if "--fps" in argv else "30"
    runs = [json.load(open(os.path.join(d, "frames.json"))) for d in (left, right)]
    n = min(len(r) for r in runs)
    title, mid, small = (ImageFont.truetype(BOLD, 28), ImageFont.truetype(BOLD, 24), ImageFont.truetype(FONT, 18))
    ff = subprocess.Popen(["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                           "-r", fps, "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", out],
                          stdin=subprocess.PIPE)
    gap = (W - 2 * PANEL_W) // 3
    for i in range(n):
        img = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(img)
        d.text((W / 2, 14), "People who do not give way, in Gazebo: the same people for both", font=title,
               fill=TEXT, anchor="mt")
        d.text((W / 2, 52), note, font=small, fill=DIM, anchor="mt")
        for k, (dir_, frames, label, colour) in enumerate(zip((left, right), runs, labels, (NAV2, OURS))):
            info = frames[i]
            x0 = gap + k * (PANEL_W + gap)
            p = panel(dir_, i, info)
            img.paste(p, (x0, 118))
            d.text((x0 + PANEL_W / 2, 84), label, font=mid, fill=colour, anchor="mt")
            y = 118 + p.height + 10
            status = f"{info['t']:5.1f} s    goals {info['reached']}/5    legs touching {info['touching']}"
            d.text((x0 + 4, y), status, font=mid, fill=TEXT)
            if info["touch"]:
                d.text((x0 + PANEL_W - 4, y), "TOUCHING", font=mid, fill=TOUCH, anchor="ra")
            elif info["done"]:
                d.text((x0 + PANEL_W - 4, y), "DONE", font=mid, fill=OURS, anchor="ra")
        d.text((W / 2, H - 12), "x6   orange: the robot and its trail (red: within 0.42 m of a person)   blue: people"
               "   green: the goal", font=small, fill=DIM, anchor="mb")
        ff.stdin.write(img.tobytes())
    ff.stdin.close()
    ff.wait()
    print(out, n, "frames")


if __name__ == "__main__":
    main(sys.argv)
