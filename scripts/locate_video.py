#!/usr/bin/env python3
"""Set down anywhere on a map and told nothing, then carried elsewhere: Nav2's
AMCL beside this node, one try recorded by `ros2/locate_compare.py --record`,
then every try of results/locate_compare.jsonl as squares.

    python3 scripts/locate_video.py OUT.mp4 AMCL.json BRAIN.json MAP.yaml
        [--upright]   # 720 x 1280, one above the other, for phones
        [--still S]   # only the frame at S seconds, as a picture
"""

import json
import math
import os
import re
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "../results/locate_compare.jsonl")
FPS = 30
BG, TEXT, DIM = (16, 20, 24), (230, 235, 240), (154, 165, 177)
NAV2, OURS = (239, 138, 154), (126, 224, 192)
BAD, GOOD, UNSURE = (255, 70, 90), (60, 200, 140), (240, 190, 80)
ROBOT, SCAN, CLOUD = (242, 115, 0), (235, 20, 60), (150, 90, 220)
STAGES = ("stood", "turned", "driven 2 m", "driven 5 m", "driven 10 m")
NAMES = ("Nav2 (AMCL)", "This node")
COLOURS = (NAV2, OURS)


def font(size, bold=True):
    for path in (f"/usr/share/fonts/opentype/inter/Inter-{'Bold' if bold else 'Regular'}.otf",
                 f"/usr/share/fonts/truetype/dejavu/DejaVuSans{'-Bold' if bold else ''}.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    raise SystemExit("no font")


def right(off):
    return off is not None and off[0] < 0.5 and off[1] < 0.35


def off(step):
    if "said" not in step:
        return None
    p, q = step["said"], step["at"]
    turn = p[2] - q[2]
    return math.dist(p[:2], q[:2]), abs(math.atan2(math.sin(turn), math.cos(turn)))


class Floor:
    """The map, drawn `width` wide at twice the size for smooth lines."""

    def __init__(self, path, width):
        text = open(path).read()
        self.res = float(re.search(r"resolution:\s*(\S+)", text)[1])
        self.origin = [float(v) for v in re.search(r"origin:\s*\[(.*?)\]", text)[1].split(",")]
        image = re.search(r"image:\s*(\S+)", text)[1]
        grey = Image.open(os.path.join(os.path.dirname(path), image)).convert("L")
        self.rows = grey.height
        self.k = 2 * width / grey.width
        # A wall a cell thick is to be seen: what is dark wins when it shrinks.
        wall = grey.point(lambda v: 255 if v < 100 else 0).resize((2 * width, round(grey.height * self.k)), Image.BILINEAR)
        room = grey.point(lambda v: 255 if v > 220 else 0).resize(wall.size, Image.NEAREST)
        base = Image.new("RGB", wall.size, (52, 60, 72))
        base.paste((222, 226, 232), mask=room)
        base.paste((60, 70, 86), mask=wall.point(lambda v: min(255, 2 * v)))
        self.base = base
        self.width, self.height = width, base.height // 2

    def px(self, x, y):
        return (x - self.origin[0]) / self.res * self.k, (self.rows - (y - self.origin[1]) / self.res) * self.k

    def draw(self, step, scan, cloud, trail, lifted):
        img = self.base.copy()
        d = ImageDraw.Draw(img)
        for x, y in cloud or []:
            u, v = self.px(x, y)
            d.ellipse([u - 3, v - 3, u + 3, v + 3], fill=CLOUD)
        path = [self.px(*p) for p in trail]
        if len(path) > 1:
            d.line(path, fill=ROBOT, width=5, joint="curve")
        u, v = self.px(*step["at"][:2])
        said = step.get("said")
        if said and scan:
            for i, r in enumerate(scan):
                if r is not None:
                    a = said[2] + math.radians(i)
                    p, q = self.px(said[0] + r * math.cos(a), said[1] + r * math.sin(a))
                    d.ellipse([p - 4, q - 4, p + 4, q + 4], fill=SCAN)
        if said:
            p, q = self.px(*said[:2])
            far = math.hypot(p - u, q - v)
            if far > 90:
                n = int(far / 18)
                for k in range(0, n, 2):
                    a, b = k / n, min((k + 1) / n, 1)
                    d.line([u + a * (p - u), v + a * (q - v), u + b * (p - u), v + b * (q - v)], fill=(20, 24, 30), width=5)
                d.ellipse([p - 22, q - 22, p + 22, q + 22], outline=(20, 24, 30), width=12)
                d.ellipse([p - 20, q - 20, p + 20, q + 20], outline=(255, 255, 255), width=6)
                d.text((min(max(p, 170), img.width - 170), q - 30 if q > 90 else q + 66), "thinks it is here", font=font(30), fill=(255, 255, 255),
                       anchor="mb", stroke_width=5, stroke_fill=(20, 24, 30))
        s = 44 if lifted else 27
        d.ellipse([u - s, v - s, u + s, v + s], fill=ROBOT, outline=(255, 255, 255), width=5)
        a = step["at"][2]
        d.line([u, v, u + s * math.cos(a), v - s * math.sin(a)], fill=(255, 255, 255), width=6)
        if not said:
            d.text((u, v - 30), "?", font=font(84), fill=UNSURE, anchor="mb", stroke_width=6, stroke_fill=(20, 24, 30))
        return img.resize((self.width, self.height), Image.LANCZOS)


class Try:
    def __init__(self, path):
        self.row = json.load(open(path))
        self.steps = self.row["steps"]
        self.marks = {s["stage"]: i for i, s in enumerate(self.steps) if "stage" in s}
        self.scans, self.clouds, scan, cloud = [], [], None, None
        for s in self.steps:
            scan, cloud = s.get("scan", scan), s.get("cloud", cloud)
            self.scans.append(scan)
            self.clouds.append(cloud)
        self.carried = self.marks[STAGES[-1]] + 1


def doing(one, i):
    after = i >= one.carried
    mark = lambda s: one.marks[f"carried off, {s}" if after else s]  # noqa: E731
    if i <= mark("stood"):
        return "carried somewhere else" if after else "set down, told nothing"
    return "turns once round" if i <= mark("turned") else "drives about"


def timeline(one):
    """Which step each frame shows: quicker once it drives."""
    out, i = [], 0.0
    hold = one.carried
    while i < len(one.steps):
        k = int(i)
        out.append(k)
        speed = 2 if doing(one, k) in ("set down, told nothing", "carried somewhere else") else 5 if doing(one, k) == "turns once round" else 9
        i += speed * 20 / FPS  # 20 steps a second
        if k < hold <= i:
            i = hold
    return out


def verdict(o, who):
    if o is None:
        return "gives no place yet" if who == "amcl" else "doesn't know yet: looks on", UNSURE
    if right(o):
        return f"knows where it is ({100 * o[0]:.0f} cm off)", GOOD
    return (f"wrong by {o[0]:.1f} m" if o[0] >= 0.5 else f"facing wrong by {math.degrees(o[1]):.0f}°"), BAD


def pair(tall, floor, tries, i):
    w, h = (720, 1280) if tall else (1280, 720)
    img = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(img)
    after = i >= tries[0].carried
    say = doing(tries[0], i)
    if tall:
        d.text((w / 2, 18), "Set down anywhere,", font=font(42), fill=TEXT, anchor="mt")
        d.text((w / 2, 68), "does it know where it is?", font=font(42), fill=TEXT, anchor="mt")
        spots = [(0, 136), (0, 636)]
        chip = (w / 2, 1178)
    else:
        d.text((w / 2, 22), "Set down anywhere, does it know where it is?", font=font(38), fill=TEXT, anchor="mt")
        gap = (w - 2 * floor.width) // 3
        spots = [(gap, 100), (2 * gap + floor.width, 100)]
        chip = (w / 2, 578)
    for (x, y), one, name, colour in zip(spots, tries, NAMES, COLOURS):
        s = one.steps[i]
        start = one.carried if after else 0
        lifted = after and i - one.carried < 12
        p = floor.draw(s, one.scans[i], one.clouds[i], [q["at"][:2] for q in one.steps[start:i + 1:4]], lifted)
        m = x + floor.width / 2
        d.text((m, y), name, font=font(30), fill=colour, anchor="mt")
        img.paste(p, (x, y + 44))
        words, c = verdict(off(s), one.row["who"])
        d.text((m, y + 44 + p.height + 34), words, font=font(38), fill=c, anchor="mm")
    box = d.textbbox(chip, say, font=font(28), anchor="mm")
    d.rounded_rectangle([box[0] - 20, box[1] - 10, box[2] + 20, box[3] + 10], 20, fill=(66, 78, 100) if say != "carried somewhere else" else (150, 84, 10))
    d.text(chip, say, font=font(28), fill=TEXT, anchor="mm")
    notes = (["orange: where it is.  red: its laser, from where it thinks it is.",
              "violet: AMCL's guesses.  One try where AMCL fails, sped up; all 72 follow."] if tall else
             ["orange: where it is.   red: what its laser sees, drawn from where it thinks it is.   violet: AMCL's guesses.",
              "AMCL with Nav2's parameters, asked to search the whole map.   One try where it fails, sped up; all 72 follow."])
    for k, line in enumerate(notes):
        d.text((w / 2, h - 56 + k * 28), line, font=font(19 if tall else 18, False), fill=DIM, anchor="mm")
    return img


def every():
    rows = [json.loads(line) for line in open(RESULTS)]
    out = []
    for who, particles in (("amcl", 2000), ("brain", None)):
        some = sorted((r for r in rows if r["who"] == who and r.get("particles") == particles and not r["people"]),
                      key=lambda r: (r["map"], r["seed"]))
        assert len(some) == 72, len(some)
        out.append(some)
    return out


def grid(tall, rows, after, stage):
    w, h = (720, 1280) if tall else (1280, 720)
    img = Image.new("RGB", (w, h), BG)
    d = ImageDraw.Draw(img)
    title = "Carried somewhere else" if after else "Set down anywhere"
    d.text((w / 2, 24), f"All 72 tries: {title.lower()}" if not tall else "All 72 tries", font=font(38), fill=TEXT, anchor="mt")
    if tall:
        d.text((w / 2, 74), title.lower(), font=font(34), fill=TEXT, anchor="mt")
    d.text((w / 2, 84 if not tall else 122), {"stood": "after standing 3 s", "turned": "after one turn"}.get(stage, f"after {stage[7:]} of driving" if stage else ""),
           font=font(30), fill=UNSURE, anchor="mt")
    n = 12
    cell = 42 if not tall else 46
    for k, (some, name, colour) in enumerate(zip(rows, NAMES, COLOURS)):
        cx, y0 = (340 + 600 * k, 140) if not tall else (360, 176 + 510 * k)
        d.text((cx, y0), name, font=font(30), fill=colour, anchor="mt")
        good = 0
        for i, r in enumerate(some):
            o = r["stages"][f"carried off, {stage}" if after else stage]["off"]
            good += right(o)
            c = (84, 94, 108) if o is None else GOOD if right(o) else BAD
            x, y = cx - n * cell / 2 + i % n * cell, y0 + 48 + i // n * cell
            d.rounded_rectangle([x + 3, y + 3, x + cell - 3, y + cell - 3], 7, fill=c)
        y = y0 + 48 + 6 * cell + 14
        d.text((cx, y), f"{good}", font=font(84), fill=colour, anchor="mt")
        d.text((cx, y + 92), "of 72 right", font=font(26), fill=TEXT, anchor="mt")
    key = [(GOOD, "right"), (BAD, "wrong"), ((84, 94, 108), "says it doesn't know")]
    x = w / 2 - 230
    for c, words in key:
        d.rounded_rectangle([x, h - 84, x + 20, h - 64], 5, fill=c)
        d.text((x + 28, h - 74), words, font=font(20, False), fill=TEXT, anchor="lm")
        x += 48 + d.textlength(words, font=font(20, False))
    d.text((w / 2, h - 28), "Nav2's own three maps, a simulated laser." if tall else
           "Nav2's own three maps, 24 places on each, a simulated laser. Right: within 0.5 m and 20 degrees.", font=font(18, False), fill=DIM, anchor="mm")
    return img


def main(argv):
    out, tall = argv[1], "--upright" in argv
    still = float(argv[argv.index("--still") + 1]) if "--still" in argv else None
    tries = [Try(p) for p in argv[2:4]]
    assert tries[0].marks == tries[1].marks
    floor = Floor(argv[4], 720 if tall else 620)
    shots = [("pair", i) for i in timeline(tries[0])]
    shots += [shots[-1]] * FPS
    for after in (False, True):
        for k, stage in enumerate(STAGES):
            shots += [("grid", after, stage)] * int(FPS * (2.6 if k == 4 else 0.7))
    if still is not None:
        shots = [shots[min(int(still * FPS), len(shots) - 1)]]
    rows = every()
    w, h = (720, 1280) if tall else (1280, 720)
    ff = None if still is not None else subprocess.Popen(
        ["ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS), "-i", "-",
         "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "24", "-preset", "slow", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    last = None
    for shot in shots:
        if shot != last:
            img = pair(tall, floor, tries, shot[1]) if shot[0] == "pair" else grid(tall, rows, *shot[1:])
            last = shot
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
