#!/usr/bin/env python3
"""Six robots that differ in names, clock and mounting, told the map and
their size only: Nav2's bringup with its own parameters, then this node, as
recorded by `ros2/bare_check.py --record DIR` (once as it is, once with
`--nav2 shipped`).

    python3 scripts/bare_video.py OUT.mp4 DIR
        [--upright]   # 720 x 1280, for phones
        [--still S]   # only the frame at S seconds, as a picture
"""

import bisect
import json
import math
import os
import re
import subprocess
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from locate_video import BAD, BG, DIM, FPS, GOOD, NAV2, OURS, ROBOT, SCAN, TEXT, UNSURE, Floor, font  # noqa: E402

GOAL = (30, 160, 90)
FAST = 5  # times real time
SHOWN_S = 53.0
WHAT = ("names as the TurtleBot3's", "other names, laser backwards", "nobody gives odom on TF",
        "slow, its IMU askew, no odom TF", "IMU without gyro, no odom TF", "laser on TF late, TwistStamped")


class Robot:
    def __init__(self, path):
        self.d = json.load(open(path))
        self.steps, self.log = self.d["steps"], self.d["log"]
        self.t = [s["t"] for s in self.steps]
        self.scans, scan = [], None
        for s in self.steps:
            scan = s.get("scan", scan)
            self.scans.append(scan)
        self.end = self.t[-1] if self.d["there"] else None

    def heard(self, words, t):
        return next((line for at, line in self.log if at <= t and words in line), None)

    def says(self, t):
        """What to write under it at `t`, and in which colour."""
        if self.end is not None and t >= self.end:
            return f"there in {self.end:.0f} s", GOOD
        i = self.at(t)
        moved = math.dist(self.steps[i]["at"][:2], self.steps[0]["at"][:2]) > 0.1
        if self.d["who"] != "brain":
            if not moved and t >= SHOWN_S:
                return f"not moved in {self.t[-1]:.0f} s", BAD
            return ("drives", TEXT) if moved else ("stands still", BAD if t > 20 else UNSURE)
        if slower := self.heard("no faster from now on", t):
            return f"learnt: does only {re.search(r'it goes ([0-9.]+)', slower)[1]} m/s", TEXT
        if not self.heard("found: ", t):
            return ("asks for the laser's place", UNSURE) if self.heard("where the laser sits", t) else ("looks what there is", UNSURE)
        if moved:
            return f"found {re.search(r'laser ([^ ,]+)', self.heard('found: ', t))[1]}", TEXT
        return ("knows where it is", TEXT) if self.heard("found itself", t) else ("looks where it is", UNSURE)

    def at(self, t):
        return max(bisect.bisect_right(self.t, t) - 1, 0)


def tile(floor, r, t):
    i = r.at(t)
    s = r.steps[i]
    img = floor.base.copy()
    d = ImageDraw.Draw(img)
    u, v = floor.px(*r.d["goal"])
    d.ellipse([u - 26, v - 26, u + 26, v + 26], outline=GOAL, width=8)
    path = [floor.px(*q["at"][:2]) for q in r.steps[:i + 1:2]]
    if len(path) > 1:
        d.line(path, fill=ROBOT, width=7, joint="curve")
    if s.get("said") and r.scans[i]:
        x, y, a = s["said"]
        mx, my, ma = r.d["mount"]
        x, y = x + mx * math.cos(a) - my * math.sin(a), y + mx * math.sin(a) + my * math.cos(a)
        for k, q in enumerate(r.scans[i]):
            if q is not None:
                b = a + ma + math.radians(k)
                p, q = floor.px(x + q * math.cos(b), y + q * math.sin(b))
                d.ellipse([p - 4, q - 4, p + 4, q + 4], fill=SCAN)
    u, v = floor.px(*s["at"][:2])
    n = 0.2 / floor.res * floor.k * 1.2
    d.ellipse([u - n, v - n, u + n, v + n], fill=ROBOT, outline=(255, 255, 255), width=5)
    a = s["at"][2]
    d.line([u, v, u + n * math.cos(a), v - n * math.sin(a)], fill=(255, 255, 255), width=6)
    return img.resize((floor.width, floor.height), Image.LANCZOS)


def frame(tall, floor, robots, who, t):
    w, h = (720, 1280) if tall else (1280, 720)
    img = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(img)
    ours = who == "brain"
    colour = OURS if ours else NAV2
    d.text((w / 2, 16), "Told only the map and the robot's" if tall else "Told only the map and the robot's size, does it drive?", font=font(36), fill=TEXT, anchor="mt")
    y = 64
    if tall:
        d.text((w / 2, 60), "size, does it drive?", font=font(36), fill=TEXT, anchor="mt")
        y = 112
    name = "This node" if ours else "Nav2, the rest as it ships"
    there = sum(r.end is not None and t >= r.end for r in robots)
    d.text((26, y), name, font=font(30), fill=colour, anchor="lt")
    d.text((w - 26, y), f"{there} of 6 there", font=font(30), fill=colour, anchor="rt")
    cols = 2 if tall else 3
    gap = (w - cols * floor.width) // (cols + 1)
    top, row = (164, floor.height + 88) if tall else (112, floor.height + 60)
    for k, r in enumerate(robots):
        x, y = gap + k % cols * (floor.width + gap), top + k // cols * row
        d.text((x + 4, y), WHAT[k], font=font(19, False), fill=TEXT, anchor="lt")
        img.paste(tile(floor, r, t), (x, y + 26))
        words, c = r.says(t)
        d.text((x + 4, y + 30 + floor.height), words, font=font(22), fill=c, anchor="lt")
    note = f"{min(t, SHOWN_S):.0f} s   x{FAST}"
    d.text((w - 26, h - 14), note, font=font(20), fill=DIM, anchor="rb")
    d.text((26, h - 14), "red: the laser, from where it believes it is" if tall else
           "red: what the laser sees, from where the robot believes it is.  Six made-up robots, one run each.", font=font(18, False), fill=DIM, anchor="lb")
    return img


def card(tall):
    w, h = (720, 1280) if tall else (1280, 720)
    img = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(img)
    a, b = (w * 0.25, w * 0.75) if tall else (w * 0.66, w * 0.86)
    y = 170 if tall else 110
    d.text((a, y), "Nav2", font=font(40), fill=NAV2, anchor="mm")
    d.text((b, y), "This node", font=font(40), fill=OURS, anchor="mm")
    rows = [("values in the settings to start from", "333", "2"), ("robots driven, told the map and the size", "1 of 6", "6 of 6"),
            ("values to change until all six drive", "2 to 25 each", "none")]
    for k, (what, p, q) in enumerate(rows):
        y = (300 + k * 210) if tall else (230 + k * 110)
        if tall:
            d.text((w / 2, y), what, font=font(29), fill=TEXT, anchor="mm")
        else:
            d.text((60, y), what, font=font(29), fill=TEXT, anchor="lm")
        y += 74 if tall else 0
        d.text((a, y), p, font=font(56 if len(p) < 8 else 36), fill=NAV2, anchor="mm")
        d.text((b, y), q, font=font(56), fill=OURS, anchor="mm")
    lines = ["Set up, Nav2 drives all six too; three then also need an EKF.", "It was told where they start and which clock they use; this node was not.",
             "Made-up robots on a drawn map, no simulator. None is a real robot yet."]
    if tall:
        lines = ["Set up, Nav2 drives all six too;", "three then also need an EKF.", "It was told where they start and which", "clock they use; this node was not.",
                 "Made-up robots on a drawn map,", "none is a real robot yet."]
    for k, line in enumerate(lines):
        d.text((w / 2, (980 if tall else 580) + k * (36 if tall else 34)), line, font=font(26 if tall else 22, False), fill=DIM, anchor="mm")
    return img


def main(argv):
    out, folder, tall = argv[1], argv[2], "--upright" in argv
    still = float(argv[argv.index("--still") + 1]) if "--still" in argv else None
    floor = Floor(os.path.join(folder, "rooms.yaml"), 345 if tall else 318)
    floor.draw = None  # its own tiles here
    who = {w: [Robot(os.path.join(folder, f"{w}_{k}.json")) for k in range(6)] for w in ("shipped", "brain")}
    n = int(SHOWN_S / FAST * FPS)
    shots = []
    for w in who:
        shots += [(w, k * FAST / FPS) for k in range(n)]
        shots += [(w, SHOWN_S)] * int(1.2 * FPS)
    shots += [None] * int(5.5 * FPS)
    if still is not None:
        shots = [shots[min(int(still * FPS), len(shots) - 1)]]
    size = "720x1280" if tall else "1280x720"
    ff = None if still is not None else subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", size, "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "24", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    last = 0
    for shot in shots:
        if shot != last:
            img, last = card(tall) if shot is None else frame(tall, floor, who[shot[0]], *shot), shot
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
