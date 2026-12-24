#!/usr/bin/env python3
"""Nav2 and the brain side by side among the same people who do not give
way, in Nav2's TB3 Gazebo world, drawn from two `tb3_compare.py` dumps
(`TB3_DUMP=1`): the robot where Gazebo has it, the people, the goals.

    python3 scripts/tb3_duel.py OUT.mp4 NAV2.jsonl BRAIN.jsonl [--speed 6]
        [--labels "Nav2 (as it ships)" "this brain (reverse:=true)"]
        [--note "the median of six runs each"]

Each X.jsonl needs its X.jsonl.tracks next to it. The people walk by sim
time from when the first leg starts; both panels are timed by where the
people are (`tb3_people.where`, so this needs ROS 2's Python), and show
them where they were in both runs. A robot within 0.42 m of a person (centres; Nav2's
robot radius and a person's) is touching and drawn red.
"""

import bisect
import json
import math
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "ros2"))
from showreel import BOLD, FONT, FPS, H, W  # noqa: E402
from tb3_people import where  # noqa: E402

PERIOD_S = 10.0  # the people's round trip
TAUS = np.arange(0.0, PERIOD_S, 0.02)
PEOPLE = np.array([[where(k, tau) for k in range(3)] for tau in TAUS])  # tau, person, xy

MAP = "/opt/ros/jazzy/share/nav2_bringup/maps/tb3_sandbox.pgm"
ORIGIN, RES = (-10.0, -10.0), 0.05
VIEW = 2.6  # m either side of the centre
PANEL = 560
CONTACT_M = 0.42
PERSON_R, ROBOT_R = 0.2, 0.22
BG = (16, 20, 24)
COL = {"free": (232, 228, 218), "wall": (70, 76, 84), "person": (66, 120, 220), "robot": (245, 140, 40),
       "touch": (239, 71, 111), "trail": (245, 140, 40), "goal": (6, 214, 160), "text": (230, 235, 240),
       "dim": (154, 165, 177), "nav2": (239, 138, 154), "ours": (126, 224, 192), "yellow": (255, 209, 102)}


def load(path):
    """(scans sorted by time, leg times, goals, when the people start)."""
    rows = [json.loads(line) for line in open(path)]
    scans = sorted((d for d in (json.loads(line) for line in open(path + ".tracks"))
                    if "scan_t" in d and d.get("real") and d.get("truth")), key=lambda d: d["scan_t"])
    first = scans[0]["truth"]
    start = next(d["scan_t"] for d in scans if d["truth"] != first)
    return scans, [r["time_s"] for r in rows], [r["goal"] for r in rows], rows, start


def map_image():
    with open(MAP, "rb") as f:
        f.readline()
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)[::-1]
    occ = img < (1 - 0.65) * 255
    # The view: VIEW m around (0, 0), drawn PANEL px wide, y up.
    out = Image.new("RGB", (PANEL, PANEL), COL["free"])
    px = out.load()
    for v in range(PANEL):
        y = VIEW - (v + 0.5) / PANEL * 2 * VIEW
        r = int((y - ORIGIN[1]) / RES)
        for u in range(PANEL):
            x = -VIEW + (u + 0.5) / PANEL * 2 * VIEW
            c = int((x - ORIGIN[0]) / RES)
            if occ[r, c]:
                px[u, v] = COL["wall"]
    return out


def to_px(x, y):
    return (x + VIEW) / (2 * VIEW) * PANEL, (VIEW - y) / (2 * VIEW) * PANEL


def circle(d, x, y, r, fill=None, outline=None, width=1):
    u, v = to_px(x, y)
    k = r / (2 * VIEW) * PANEL
    d.ellipse([u - k, v - k, u + k, v + k], fill=fill, outline=outline, width=width)


class Run:
    def __init__(self, path):
        self.scans, self.legs, self.goals, self.rows, self.start = load(path)
        # Each scan's time by where the people are, from the first leg's
        # start: the round trip's phase, unwrapped by the scan's own time.
        self.ts = []
        for d in self.scans:
            err = np.linalg.norm(PEOPLE - np.array(d["truth"])[None], axis=2).sum(axis=1)
            tau = TAUS[int(err.argmin())]
            since = d["scan_t"] - self.start
            self.ts.append(self.start + tau + PERIOD_S * round((since - tau) / PERIOD_S))
        if np.linalg.norm(PEOPLE[0] - np.array(self.scans[0]["truth"]), axis=1).max() > 0.05:
            # People started elsewhere (TB3_PEOPLE_START): the scans' own times.
            self.ts = [d["scan_t"] for d in self.scans]
        self.ends = np.cumsum(self.legs).tolist()
        self.trail = []
        self.touching = set()

    def at(self, t):
        i = min(max(bisect.bisect_left(self.ts, self.start + t), 0), len(self.scans) - 1)
        return self.scans[i]

    def leg(self, t):
        return next((k for k, e in enumerate(self.ends) if t < e), None)

    def draw(self, base, t, label, colour):
        img = base.copy()
        d = ImageDraw.Draw(img)
        done = t >= self.ends[-1]
        s = self.at(min(t, self.ends[-1]))
        x, y, yaw = s["real"]
        k = self.leg(t)
        if k is not None:
            gx, gy = self.goals[k][:2]
            circle(d, gx, gy, 0.12, outline=COL["goal"], width=3)
        if not done:
            self.trail.append(to_px(x, y))
        if len(self.trail) > 1:
            d.line(self.trail[-400:], fill=COL["trail"], width=2)
        for px_, py_ in s["truth"]:
            circle(d, px_, py_, PERSON_R, fill=COL["person"])
        near = min(math.hypot(x - a, y - b) for a, b in s["truth"])
        touch = near < CONTACT_M and not done
        if touch and k is not None:
            self.touching.add(k)
        rc = COL["touch"] if touch else COL["robot"]
        circle(d, x, y, ROBOT_R, fill=rc)
        u, v = to_px(x, y)
        k_ = ROBOT_R / (2 * VIEW) * PANEL
        d.line([u, v, u + k_ * math.cos(yaw), v - k_ * math.sin(yaw)], fill=(20, 20, 20), width=3)
        if touch:
            circle(d, x, y, CONTACT_M, outline=COL["touch"], width=3)
        reached = sum(r["result"] == "SUCCEEDED" and r["off_m"] <= 0.5 for r, e in zip(self.rows, self.ends) if t >= e)
        return img, {"label": label, "colour": colour, "time": min(t, self.ends[-1]), "done": done,
                     "reached": reached, "touching": len(self.touching), "touch": touch}


def frame(left, right, t, fonts, note):
    _, mid, small, speed = fonts
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    d.text((W / 2, 22), "People who do not give way: Gazebo, the same people for both", font=mid,
           fill=COL["text"], anchor="mt")
    d.text((W / 2, 58), note, font=small, fill=COL["dim"], anchor="mt")
    for k, (panel, info) in enumerate((left, right)):
        x0 = 60 + k * (PANEL + 40)
        img.paste(panel, (x0, 120))
        d.text((x0 + PANEL / 2, 88), info["label"], font=mid, fill=COL[info["colour"]], anchor="mt")
        status = (f"{info['time']:5.1f} s   goals {info['reached']}/5   legs touching {info['touching']}"
                  + ("   DONE" if info["done"] else ""))
        d.text((x0 + 8, 128), status, font=small, fill=(20, 20, 20))
        if info["touch"]:
            d.text((x0 + PANEL - 8, 128), "TOUCHING", font=small, fill=COL["touch"], anchor="ra")
    d.text((W / 2, H - 18), f"x{speed:.0f}   orange: robot (red: within 0.42 m of a person)   blue: people"
           "   green ring: goal", font=small, fill=COL["dim"], anchor="mb")
    return img


def main(argv):
    out, nav2, brain = argv[1], argv[2], argv[3]
    speed = float(argv[argv.index("--speed") + 1]) if "--speed" in argv else 6.0
    labels = (argv[argv.index("--labels") + 1], argv[argv.index("--labels") + 2]) if "--labels" in argv \
        else ("Nav2 (as it ships)", "this brain")
    note = argv[argv.index("--note") + 1] if "--note" in argv else ""
    a, b = Run(nav2), Run(brain)
    base = map_image()
    fonts = (ImageFont.truetype(BOLD, 34), ImageFont.truetype(BOLD, 26), ImageFont.truetype(FONT, 18), speed)
    end = max(a.ends[-1], b.ends[-1]) + 1.5
    n = int(end / speed * FPS)
    ff = subprocess.Popen(["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                           "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", out],
                          stdin=subprocess.PIPE)
    for i in range(n):
        t = i * speed / FPS
        left = a.draw(base, t, labels[0], "nav2")
        right = b.draw(base, t, labels[1], "ours")
        ff.stdin.write(frame(left, right, t, fonts, note).tobytes())
    ff.stdin.close()
    ff.wait()
    print(out, f"{n / FPS:.1f} s")


if __name__ == "__main__":
    main(sys.argv)
