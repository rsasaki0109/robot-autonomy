#!/usr/bin/env python3
"""What being pushed by a person does to where a robot believes it is: two
runs drawn in 3D by `ros2/tb3_render3d.py`, Nav2's and the brain's, from the
same start among the same people; over them the laser's returns from where
each believes it is (on the walls, as long as it is right).

    python3 scripts/tb3_pushed.py --times NAV2.jsonl BRAIN.jsonl TIMES.json
    python3.12 scripts/ros2/tb3_render3d.py NAV2.jsonl F_NAV2 --times TIMES.json
    python3.12 scripts/ros2/tb3_render3d.py BRAIN.jsonl F_BRAIN --times TIMES.json
    python3 scripts/tb3_pushed.py OUT.mp4 F_NAV2 F_BRAIN NAV2.jsonl BRAIN.jsonl
        [--upright]   # 720 x 1280, one above the other, for phones
"""

import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from showreel import BOLD, FONT, H, W  # noqa: E402

FPS = 30
PANEL_W, TOP = 620, 122
BG, TEXT, DIM = (16, 20, 24), (230, 235, 240), (154, 165, 177)
NAV2, OURS = (239, 138, 154), (126, 224, 192)
TRAIL, TOUCH, SCAN = (242, 115, 0), (230, 13, 38), (235, 20, 60)
LOST_M = 0.35  # as in results/tb3_people_compare.txt
END = [("Pushed about by people, 16 starts each", "Nav2", "this planner"),
       ("runs that lost their place on the map", "8 of 16", "0 of 16"),
       ("goals really reached", "59 of 80", "80 of 80"),
       ("five goals, where all were reached", "58 s", "57 s")]
# Both are pushed in here (s, start 14): shown at real speed.
SLOW = (36.0, 43.0)


def rows(path):
    return [json.loads(line) for line in open(path)]


def claim(nav2):
    """When Nav2 first says a goal is reached that is not (s), and how far
    from it the robot is (m)."""
    t = 0.0
    for r in nav2:
        t += r["time_s"]
        if r["result"] == "SUCCEEDED" and r["off_m"] > 0.5:
            return t, r["off_m"]
    raise SystemExit("Nav2 claims no goal it did not reach in this run")


def speed(t, said):
    """How fast the film goes: slower from where both are pushed until Nav2
    says it is at a goal it is not at."""
    return 1 if SLOW[0] <= t < SLOW[1] else 2 if SLOW[1] <= t < said else 5


def timeline(said, end):
    """The run's time at each frame; it stops where Nav2 says so."""
    out, t = [], 0.0
    while t < end:
        out.append(round(t, 3))
        t += speed(t, said) / FPS
        if out[-1] < said <= t:
            t = said + 0.05
    return out


def dashed(d, p, q, fill, width):
    n = max(int(math.hypot(q[0] - p[0], q[1] - p[1]) / 9), 1)
    for k in range(0, n, 2):
        a, b = k / n, min((k + 1) / n, 1.0)
        d.line([p[0] + a * (q[0] - p[0]), p[1] + a * (q[1] - p[1]), p[0] + b * (q[0] - p[0]), p[1] + b * (q[1] - p[1])],
               fill=fill, width=width)


def panel(dir_, i, info, small, width=PANEL_W):
    img = Image.open(os.path.join(dir_, f"{i:05d}.png")).convert("RGB")
    k = width / img.width * 2  # drawn at twice the size, for smooth lines
    img = img.resize((width * 2, round(img.height * k)), Image.LANCZOS)
    d = ImageDraw.Draw(img)
    trail = [(u * k, v * k) for u, v in info["trail"][-90:]]
    if len(trail) > 1:
        d.line(trail, fill=TRAIL, width=5, joint="curve")
    for u, v in info["scan"] or []:
        d.ellipse([u * k - 5, v * k - 5, u * k + 5, v * k + 5], fill=SCAN)
    if info["ring"]:
        d.line([(u * k, v * k) for u, v in info["ring"]], fill=TOUCH, width=8)
    off = None
    if info["believed"]:
        off = math.dist(info["believed"][:2], info["real"][:2])
        if off > LOST_M:
            (a, b), (u, v) = ([c * k for c in info[q]] for q in ("at", "believed_at"))
            dashed(d, (a, b), (u, v), (255, 255, 255), 6)
            d.ellipse([u - 26, v - 26, u + 26, v + 26], outline=(255, 255, 255), width=7)
            d.text((u, v - 34), "believes it is here", font=small, fill=(255, 255, 255), anchor="mb",
                   stroke_width=5, stroke_fill=(20, 20, 20))
    return img.resize((width, img.height // 2), Image.LANCZOS), off


def pace(t, said):
    x = speed(t, said)
    return ("real speed", TEXT) if x == 1 else (f"x{x}", DIM)


def upright(i, dirs, frames, first, now):
    """A frame of 720 x 1280: Nav2 above, the brain below."""
    f = lambda size, face=BOLD: ImageFont.truetype(face, size)  # noqa: E731
    img = Image.new("RGB", (720, 1280), BG)
    d = ImageDraw.Draw(img)
    d.text((360, 12), "People push the robot.", font=f(36), fill=TEXT, anchor="mt")
    d.text((360, 56), "Does it still know where it is?", font=f(36), fill=TEXT, anchor="mt")
    for k, (dir_, fr, label, colour) in enumerate(zip(dirs, frames, ("Nav2 (AMCL)", "This planner"), (NAV2, OURS))):
        info, y = fr[i], 108 + k * 540
        p, off = panel(dir_, i, info, f(40), 720)
        img.paste(p.crop((0, 56, 720, 540)), (0, y + 48))
        d.text((14, y + 24), label, font=f(32), fill=colour, anchor="lm")
        if off is not None:
            d.text((706, y + 24), f"off by {off:.2f} m", font=f(32), fill=(255, 70, 90) if off > LOST_M else OURS, anchor="rm")
        d.rounded_rectangle([10, y + 484, 232, y + 524], 8, fill=(20, 24, 30))
        d.text((121, y + 504), f"goals {info['reached']} of 5", font=f(27), fill=TEXT, anchor="mm")
        if info["touch"]:
            d.rounded_rectangle([540, y + 58, 710, y + 106], 10, fill=TOUCH)
            d.text((625, y + 82), "PUSHED", font=f(32), fill=(255, 255, 255), anchor="mm")
        if k == 0 and now:
            d.rounded_rectangle([60, y + 150, 660, y + 280], 14, fill=(20, 24, 30), outline=NAV2, width=4)
            d.text((360, y + 190), "Nav2: “goal reached”", font=f(42), fill=NAV2, anchor="mm")
            d.text((360, y + 244), f"it is {first[1]:.1f} m away from it", font=f(33), fill=TEXT, anchor="mm")
    say, colour = pace(frames[0][i]["t"], first[0])
    d.text((14, 1210), "red: the laser's view, from", font=f(22, FONT), fill=DIM, anchor="lm")
    d.text((14, 1240), "where it believes it is.  blue: people", font=f(22, FONT), fill=DIM, anchor="lm")
    d.text((706, 1210), f"{max(fr[i]['t'] for fr in frames):.0f} s   {say}", font=f(28), fill=colour, anchor="rm")
    d.text((706, 1240), "one of 16 starts", font=f(22, FONT), fill=DIM, anchor="rm")
    return img


def upright_end():
    f = lambda size, face=BOLD: ImageFont.truetype(face, size)  # noqa: E731
    card = Image.new("RGB", (720, 1280), BG)
    c = ImageDraw.Draw(card)
    c.text((360, 190), "Pushed about by people", font=f(42), fill=(255, 255, 255), anchor="mm")
    c.text((360, 244), "16 starts each", font=f(32), fill=DIM, anchor="mm")
    c.text((200, 340), END[0][1], font=f(38), fill=NAV2, anchor="mm")
    c.text((520, 340), END[0][2], font=f(38), fill=OURS, anchor="mm")
    for k, (what, a, b) in enumerate(END[1:]):
        y = 440 + k * 200
        c.text((360, y), what, font=f(29), fill=TEXT, anchor="mm")
        c.text((200, y + 72), a, font=f(54), fill=NAV2, anchor="mm")
        c.text((520, y + 72), b, font=f(54), fill=OURS, anchor="mm")
    for k, line in enumerate(("Simulation, ROS 2 Jazzy, TurtleBot3.", "Lost: more than 0.35 m off at any time.",
                              "Shown: the start where both are pushed at once.", "Both still touch people.")):
        c.text((360, 1070 + k * 36), line, font=f(25, FONT), fill=DIM, anchor="mm")
    return card


def main(argv):
    if argv[1] == "--times":
        nav2, brain = rows(argv[2]), rows(argv[3])
        end = max(sum(r["time_s"] for r in one) for one in (nav2, brain)) + 0.5
        json.dump(timeline(claim(nav2)[0], end), open(argv[4], "w"))
        return
    out, dirs = argv[1], argv[2:4]
    frames = [json.load(open(os.path.join(d, "frames.json"))) for d in dirs]
    first = claim(rows(argv[4]))
    n = min(len(f) for f in frames)
    f = lambda size, face=BOLD: ImageFont.truetype(face, size)  # noqa: E731
    tall = "--upright" in argv
    w, h = (720, 1280) if tall else (W, H)
    title, mid, big, small, tag = f(29), f(24), f(30), f(18, FONT), f(30)
    ff = subprocess.Popen(["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
                           "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "24",
                           "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    gap = (W - 2 * PANEL_W) // 3
    img = None
    for i in range(n):
        t = frames[0][i]["t"]
        says = i and frames[0][i - 1]["t"] < first[0] <= t
        if tall:
            img = upright(i, dirs, frames, first, says)
            for _ in range(int(3.2 * FPS) if says else 1):
                ff.stdin.write(img.tobytes())
            continue
        img = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(img)
        d.text((W / 2, 12), "People push the robot. Does it still know where it is?", font=title, fill=TEXT, anchor="mt")
        d.text((W / 2, 50), "Nav2's own Gazebo world, the same start and people for both; red: what the laser sees, "
               "from where the robot believes it is", font=small, fill=DIM, anchor="mt")
        for k, (dir_, fr, label, colour) in enumerate(zip(dirs, frames, ("Nav2 (AMCL)", "This planner"), (NAV2, OURS))):
            info = fr[i]
            x0 = gap + k * (PANEL_W + gap)
            p, off = panel(dir_, i, info, tag)
            img.paste(p, (x0, TOP))
            d.text((x0 + PANEL_W / 2, 84), label, font=mid, fill=colour, anchor="mt")
            y = TOP + p.height + 8
            lost = off is not None and off > LOST_M
            d.text((x0 + 4, y), "off by" if off is not None else "", font=mid, fill=DIM)
            d.text((x0 + 92, y - 5), f"{off:.2f} m" if off is not None else "", font=big, fill=TOUCH if lost else OURS)
            d.text((x0 + PANEL_W - 4, y), f"goals {info['reached']} of 5   {info['t']:.0f} s", font=mid, fill=TEXT, anchor="ra")
            if info["touch"]:
                d.rounded_rectangle([x0 + PANEL_W - 142, TOP + 10, x0 + PANEL_W - 10, TOP + 46], 8, fill=TOUCH)
                d.text((x0 + PANEL_W - 76, TOP + 28), "PUSHED", font=mid, fill=(255, 255, 255), anchor="mm")
        say, colour = pace(t, first[0])
        d.text((W / 2, H - 46), say, font=big, fill=colour, anchor="mb")
        d.text((W / 2, H - 14), "orange: the way it went   blue: people   green: the goal   "
               "one of 16 starts, picked because both are pushed at the same moment", font=small, fill=DIM, anchor="mb")
        hold = 1
        if says:
            hold = int(3.2 * FPS)
            x0, y = gap, TOP + 150
            d.rounded_rectangle([x0 + 40, y, x0 + PANEL_W - 40, y + 96], 12, fill=(20, 24, 30), outline=NAV2, width=3)
            d.text((x0 + PANEL_W / 2, y + 28), "Nav2: “goal reached”", font=big, fill=NAV2, anchor="mm")
            d.text((x0 + PANEL_W / 2, y + 68), f"it is {first[1]:.1f} m away from it", font=mid, fill=TEXT, anchor="mm")
        for _ in range(hold):
            ff.stdin.write(img.tobytes())
    for i in range(int(5.0 * FPS)):
        if i == 0 and tall:
            card = upright_end()
        elif i == 0:
            card = Image.new("RGB", (W, H), BG)
            c = ImageDraw.Draw(card)
            for k, (what, a, b) in enumerate(END):
                y = 190 + k * 92
                c.text((70, y), what, font=mid if k else big, fill=TEXT if k else (255, 255, 255), anchor="lm")
                c.text((850, y), a, font=big, fill=NAV2, anchor="mm")
                c.text((1110, y), b, font=big, fill=OURS, anchor="mm")
            c.text((W / 2, 610), "Simulation, ROS 2 Jazzy, TurtleBot3. Lost: more than 0.35 m off at any time. "
                   "Both still touch people.", font=small, fill=DIM, anchor="mm")
        ff.stdin.write(Image.blend(img, card, min(i / 12, 1.0)).tobytes())
    ff.stdin.close()
    ff.wait()
    print(out, n, "frames, runs to", t, "s")


if __name__ == "__main__":
    main(sys.argv)
