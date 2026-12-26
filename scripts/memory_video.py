#!/usr/bin/env python3
"""The memory and the processor time Nav2 and this node take on the same
drive, side by side, on the sandbox's own map and on a 100 m one, a square
for every MB: as recorded by

    TB3_TRACE=1 [TB3_MAP_M=100] python3.12 scripts/ros2/tb3_memory.py MODE DIR/MODE_SIDE.jsonl ...

for MODE nav2, brain and SIDE 20, 100.

    python3 scripts/memory_video.py OUT.mp4 DIR
        [--upright]   # 720 x 1280, for phones
        [--still S]   # only the frame at S seconds, as a picture
"""

import bisect
import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from locate_video import BG, DIM, FPS, GOOD, NAV2, OURS, ROBOT, TEXT, font  # noqa: E402

MAP = "/opt/ros/jazzy/share/nav2_bringup/maps/tb3_sandbox.pgm"  # 0.05 m a cell
FAST = 8  # times real time
CELL = 12  # px, a square of 1 MB
WHO = (("nav2", "Nav2", NAV2), ("brain", "This node", OURS))
OFF = (44, 52, 62)


class Drive:
    """One run: memory, processor time and the way driven, from the first goal's start."""

    def __init__(self, path):
        rows = [json.loads(line) for line in open(path + ".memory")]
        way = [json.loads(line) for line in open(path + ".trace")]
        goals = [json.loads(line) for line in open(path)]
        self.there = sum(g["result"] == "SUCCEEDED" for g in goals)
        t0 = way[0][0]
        self.way = [(w[0] - t0, *w[1:]) for w in way]
        self.way_t = [w[0] for w in self.way]
        self.end = self.way[-1][0]
        self.seconds = sum(g["time_s"] for g in goals)  # the simulation's
        self.t = [r["at"] - t0 for r in rows]
        self.mb = [sum(v[0] for v in r["mb"].values()) for r in rows]
        # What a process that has ended had used stays used.
        last, self.used = {}, []
        for r in rows:
            last.update(r["cpu_s"])
            self.used.append(sum(last.values()))

    def index(self, t):
        return max(bisect.bisect_right(self.t, min(t, self.end)) - 1, 0)

    def cpu(self, t, over=3.0):
        """% of one core over the last `over` s."""
        b = self.index(t)
        a = self.index(self.t[b] - over)
        return 100 * (self.used[b] - self.used[a]) / max(self.t[b] - self.t[a], 1e-3)

    def average(self):
        """% of one core from the first goal's end to the last's, as tb3_memory.py has it."""
        first = next(w[0] for w in self.way if w[1] >= 1)
        a, b = self.index(first), self.index(self.end)
        return 100 * (self.used[b] - self.used[a]) / (self.t[b] - self.t[a])

    def most(self):
        return max(self.mb)


def room(side):
    grey = Image.open(MAP).convert("L")
    u, v = 200, grey.height - 200  # the map's origin
    crop = grey.crop((u - 58, v - 58, u + 58, v + 58))
    wall = crop.point(lambda v: 255 if v < 100 else 0).resize((2 * side, 2 * side), Image.BILINEAR)
    free = crop.point(lambda v: 255 if v > 220 else 0).resize((2 * side, 2 * side), Image.NEAREST)
    img = Image.new("RGB", (2 * side, 2 * side), (52, 60, 72))
    img.paste((222, 226, 232), mask=free)
    img.paste((60, 70, 86), mask=wall.point(lambda v: min(255, 2 * v)))
    return img


def driven(base, run, t):
    img = base.copy()
    d = ImageDraw.Draw(img)
    k = img.width / 5.8
    i = max(bisect.bisect_right(run.way_t, t) - 1, 0)
    pts = [(img.width / 2 + x * k, img.height / 2 - y * k) for _, _, x, y, _ in run.way[:i + 1]]
    if len(pts) > 1:
        d.line(pts, fill=ROBOT, width=5, joint="curve")
    (u, v), a, n = pts[-1], run.way[i][4], 0.2 * k
    d.ellipse([u - n, v - n, u + n, v + n], fill=ROBOT, outline=(255, 255, 255), width=4)
    d.line([u, v, u + n * math.cos(a), v - n * math.sin(a)], fill=(255, 255, 255), width=5)
    return img.resize((base.width // 2, base.height // 2), Image.LANCZOS)


def graph(d, box, run, t, colour, top=150):
    x0, y0, x1, y1 = box
    at = [(q, x0 + (x1 - x0) * q / SPAN) for q in (k * 0.5 for k in range(int(min(t, run.end) * 2) + 1))]
    y = y1 - (y1 - y0) * 100 / top
    d.line([x0, y1, x1, y1], fill=DIM)
    d.line([x0, y, x1, y], fill=OFF, width=2)
    d.text((x1, y - 3), "one core", font=font(15, False), fill=DIM, anchor="rb")
    pts = [(x, y1 - (y1 - y0) * min(run.cpu(q), top) / top) for q, x in at]
    if len(pts) > 1:
        d.polygon([(pts[0][0], y1), *pts, (pts[-1][0], y1)], fill=tuple(int(c * 0.35 + b * 0.65) for c, b in zip(colour, BG)))
        d.line(pts, fill=colour, width=3)


def squares(d, x, y, cols, now, most, colour):
    """A square for every MB held, those held before and let go dim."""
    for k in range(math.ceil(most)):
        u, v = x + k % cols * CELL, y + k // cols * CELL
        d.rectangle([u, v, u + CELL - 3, v + CELL - 3], fill=colour if k < round(now) else OFF)


SPAN = 100.0  # s, the graph's width; set in main


def frame(tall, base, runs, side, t):
    w, h = (720, 1280) if tall else (1280, 720)
    img = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(img)
    title = f"The same drive, on a {side} m map"
    d.text((w / 2, 16), title, font=font(36), fill=TEXT, anchor="mt")
    wide = 340 if tall else 600
    for k, ((who, name, colour), x) in enumerate(zip(WHO, (13, 367) if tall else (26, 654))):
        run = runs[who, side]
        i = run.index(t)
        mb, most = run.mb[i], max(run.mb[:i + 1])
        m = base.width // 2
        d.text((x, 66), name, font=font(30), fill=colour, anchor="lt")
        done = t >= run.end
        d.text((x + wide, 70), f"5 goals: {run.end:.0f} s" if done else f"{t:.0f} s", font=font(24), fill=GOOD if done else DIM, anchor="rt")
        img.paste(driven(base, run, t), (x, 108))
        gx, gy = (x, 108 + m + 14) if tall else (x + m + 20, 108)
        end = x + wide
        d.text((gx, gy), "processor", font=font(20, False), fill=DIM, anchor="lt")
        d.text((end, gy - 3), f"{run.average() if done else run.cpu(t):.0f} %" + (" on average" if done else ""), font=font(28), fill=colour, anchor="rt")
        graph(d, (gx, gy + 36, end, gy + (150 if tall else m - 1)), run, t, colour)
        y = gy + 172 if tall else 108 + m + 18
        d.text((x, y + 8), "a square: 1 MB" if tall else "memory: a square is 1 MB, dim: given back", font=font(20, False), fill=DIM, anchor="lt")
        d.text((end, y), f"{mb:.0f} MB", font=font(36), fill=colour, anchor="rt")
        squares(d, x, y + 46, wide // CELL, mb, most, colour)
    foot = "Nav2's TurtleBot3 simulation, navigation and localisation together, the simulator left out"
    if tall:
        d.text((14, h - 40), "Nav2's TurtleBot3 simulation; navigation and", font=font(18, False), fill=DIM, anchor="lb")
        foot = "localisation, the simulator left out"
    d.text((14 if tall else 26, h - 14), foot, font=font(18, False), fill=DIM, anchor="lb")
    d.text((w - 16, h - 14), f"x{FAST}", font=font(20), fill=DIM, anchor="rb")
    return img


def card(tall, runs):
    w, h = (720, 1280) if tall else (1280, 720)
    img = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(img)
    a, b = (w * 0.25, w * 0.75) if tall else (w * 0.64, w * 0.86)
    y = 150 if tall else 90
    d.text((a, y), "Nav2", font=font(40), fill=NAV2, anchor="mm")
    d.text((b, y), "This node", font=font(40), fill=OURS, anchor="mm")
    rows = [("most memory held, 20 m map", *(f"{runs[k, 20].most():.0f} MB" for k in ("nav2", "brain"))),
            ("most memory held, 100 m map", *(f"{runs[k, 100].most():.0f} MB" for k in ("nav2", "brain"))),
            ("processor, of one core", *(f"{runs[k, 20].average():.0f} %" for k in ("nav2", "brain")))]
    for k, (what, p, q) in enumerate(rows):
        y = (270 + k * 190) if tall else (200 + k * 105)
        d.text((w / 2, y) if tall else (60, y), what, font=font(30), fill=TEXT, anchor="mm" if tall else "lm")
        y += 70 if tall else 0
        d.text((a, y), p, font=font(54), fill=NAV2, anchor="mm")
        d.text((b, y), q, font=font(54), fill=OURS, anchor="mm")
    lines = ["One run each, nobody about, each with its usual settings for this robot.",
             "Among people this node takes more: 31 to 52 MB and 7 to 18 % (64 runs).",
             "Nav2 has more in it: this drives with a 2D laser and little else, and nearer the walls."]
    if tall:
        lines = ["One run each, nobody about, each with", "its usual settings for this robot.", "Among people this node takes more:",
                 "31 to 52 MB and 7 to 18 % (64 runs).", "Nav2 has more in it: this drives with a 2D", "laser and little else, and nearer the walls."]
    for k, line in enumerate(lines):
        d.text((w / 2, (900 if tall else 545) + k * 36), line, font=font(26 if tall else 22, False), fill=DIM, anchor="mm")
    return img


def main(argv):
    global SPAN
    out, folder, tall = argv[1], argv[2], "--upright" in argv
    still = float(argv[argv.index("--still") + 1]) if "--still" in argv else None
    runs = {(who, side): Drive(os.path.join(folder, f"{who}_{side}.jsonl")) for who, _, _ in WHO for side in (20, 100)}
    for k, r in runs.items():
        print(k, f"{r.there} of 5 goals, {r.end:.0f} s ({r.seconds:.0f} s simulated), {r.most():.1f} MB, {r.average():.1f} %")
    SPAN = max(r.end for r in runs.values())
    base = room(230 if tall else 210)
    shots = []
    for side in (20, 100):
        end = max(r.end for (_, s), r in runs.items() if s == side)
        shots += [(side, k * FAST / FPS) for k in range(math.ceil(end / FAST * FPS))]
        shots += [(side, end + 1)] * int(1.8 * FPS)
    shots += [None] * int(6 * FPS)
    if still is not None:
        shots = [shots[min(int(still * FPS), len(shots) - 1)]]
    size = "720x1280" if tall else "1280x720"
    ff = None if still is not None else subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", size, "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "24", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    last = 0
    for shot in shots:
        if shot != last:
            img, last = card(tall, runs) if shot is None else frame(tall, base, runs, *shot), shot
        if ff:
            ff.stdin.write(img.tobytes())
    if ff:
        ff.stdin.close()
        ff.wait()
    else:
        img.save(out)
    print(out, round(len(shots) / FPS, 1), "s")


if __name__ == "__main__":
    main(sys.argv)
