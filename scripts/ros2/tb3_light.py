#!/usr/bin/env python3
"""The TB3 sandbox with walking people, without Gazebo or ROS running: the
same map, goals, lanes and brain (`nav_brain`), `brain_node.py`'s own
follower, and a point of a robot that speeds up and turns as Gazebo's
waffle may. A run of five goals takes some seconds, so flags can be held
against each other over many starts of the people, where Gazebo
(`tb3_compare.py --people`) starts them one way, or `TB3_PEOPLE_START`'s.

    source /opt/ros/jazzy/setup.bash
    python3.12 scripts/ros2/tb3_light.py [--runs 24] [--first 0] [--jobs 3] [--legs 5] \\
        [--give-way M] [--rest S] \\
        [--scan-hz 5] [--shins] NAME="extra brain flags" [NAME="..."]

Every NAME runs the launch file's default flags and its own after them (a
flag given twice counts by its first, so the own ones go in front), over the
same starts. Start 0 is Gazebo's. `--rest S`: people stand up to S seconds, anew
each time, before they turn back at the end of their lane. `--scan-hz`: the
laser's scans a second (Gazebo's: 5), the plans as often as before. `--shins`:
the laser sees each person's two legs, walking, not a round body. What it leaves
out: a person walking into the robot does not push it (they pass through each
other), so a contact does not cost the localisation; the pose is out by a few
centimetres, wandering, as AMCL's. To see what costs what, among the flags:
TRUTH tells the brain where the people are and how they walk, QUICK has the
robot speed up and SPIN turn as told at once; @NAME=VALUE sets the follower's
NAME (`foresee` and `max_speed` are the launch file's: @foresee=0 for without).
"""

import json
import math
import os
import random
import re
import subprocess
import sys
import threading
from concurrent.futures import ProcessPoolExecutor
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tb3_compare  # noqa: E402
from brain_node import Brain, wrap  # noqa: E402
from foresee import Walls  # noqa: E402

BRAIN = os.path.join(HERE, "../../target/release/examples/nav_brain")
LANES = [((-2.0, 0.55), (2.0, 0.55)), ((-0.55, -2.0), (-0.55, 2.0)), ((0.55, 2.0), (0.55, -2.0))]
PHASES = [0.0, 0.35, 0.7]
WALK, PERSON, TOUCH = 0.8, 0.2, tb3_compare.CONTACT_M
# The waffle's DiffDrive (gz_waffle.sdf.xacro): m/s, m/s², rad/s, rad/s².
V, A, W, B = 0.46, 1.0, 1.9, 2.0
DT, SCAN_S, CONTROL_S, REPLAN_S = 0.01, 0.2, 0.05, 0.4
LASER_X, RANGE = -0.064, 8.0
# A leg at the laser's height: its radius, how far to a side of the person,
# how far a step takes it before and behind them, and what two steps cover (m).
SHIN, APART, STEP, STRIDE = 0.06, 0.1, 0.2, 1.1


def default_args():
    text = open(os.path.join(HERE, "tb3_brain.launch.py")).read()
    return " ".join(re.findall(r'"([^"]*)"', re.search(r"BRAIN_ARGS = \((.*?)\)\n", text, re.S).group(1))).split()


class World:
    def __init__(self):
        import yaml
        from PIL import Image

        import tb3_scene

        path = tb3_scene.map_yaml()
        meta = yaml.safe_load(open(path))
        im = np.array(Image.open(os.path.join(os.path.dirname(path), meta["image"])))[::-1]
        self.res, self.origin = meta["resolution"], meta["origin"][:2]
        wall = im < 100
        at = np.argwhere(wall)
        self.cells = Walls(at, self.res, self.origin)
        rows = [((np.arange(wall.shape[1])[:, None] - at[:, 1]) ** 2 + (j - at[:, 0]) ** 2).min(1) for j in range(wall.shape[0])]
        self.gap = np.sqrt(np.array(rows)) * self.res
        cells = np.where(wall, 100, np.where(im > 250, 0, -1)).ravel()
        cut = np.flatnonzero(np.diff(cells)) + 1
        runs = [[int(c[0]), len(c)] for c in np.split(cells, cut)]
        self.message = {"map": {"resolution": self.res, "origin": list(self.origin), "width": im.shape[1],
                                "height": im.shape[0], "runs": runs}}

    def clear(self, x, y):
        """How far the nearest wall cell's centre is (m)."""
        i = np.clip(((np.asarray(x) - self.origin[0]) / self.res).astype(int), 0, self.gap.shape[1] - 1)
        j = np.clip(((np.asarray(y) - self.origin[1]) / self.res).astype(int), 0, self.gap.shape[0] - 1)
        return self.gap[j, i]

    def scan(self, pose, people, noise):
        x, y = pose[0] + LASER_X * math.cos(pose[2]), pose[1] + LASER_X * math.sin(pose[2])
        a = pose[2] + np.arange(360) * 6.28 / 359
        c, s, r = np.cos(a), np.sin(a), np.zeros(360)
        for _ in range(60):
            step = self.clear(x + r * c, y + r * s) - 0.5 * self.res
            r = np.minimum(r + np.maximum(step, 0.0), RANGE + 1)
        for px, py, size in people:
            dx, dy = px - x, py - y
            along, across = dx * c + dy * s, np.abs(dx * s - dy * c)
            hit = (across < size) & (along > 0)
            near = np.maximum(along - np.sqrt(np.maximum(size**2 - across**2, 0.0)), 0.02)
            r = np.where(hit, np.minimum(r, near), r)
        r = r + noise.normal(0.0, 0.01, 360)
        return [round(float(v), 3) if v < RANGE else None for v in r]


def on_lane(k, walked):
    (ax, ay), (bx, by) = LANES[k]
    length = math.hypot(bx - ax, by - ay)
    s = walked % (2 * length)
    f, way = (s / length, 1.0) if s < length else (2 - s / length, -1.0)
    return ax + (bx - ax) * f, ay + (by - ay) * f, way * (bx - ax) / length, way * (by - ay) / length


def seen(person, walked, shins):
    """What the laser meets of someone: circles (x, y, radius)."""
    x, y, ux, uy = person
    if not shins:
        return [(x, y, PERSON)]
    swing = STEP * math.sin(2 * math.pi * walked / STRIDE)
    return [(x + side * (swing * ux - APART * uy), y + side * (swing * uy + APART * ux), SHIN) for side in (1, -1)]


def drive(world, flags, seed, legs, give_way, rest=0.0, scan_s=SCAN_S, shins=False):
    rng, noise = random.Random(seed), np.random.default_rng(seed)
    walked = [2 * 4.0 * (PHASES[k] if seed == 0 else rng.random()) for k in range(3)]
    rests, resting = random.Random(seed + 1), [0.0] * 3
    proc = subprocess.Popen([BRAIN, *(f for f in flags if f not in ("TRUTH", "QUICK", "SPIN") and f[0] != "@")], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def send(o):
        proc.stdin.write(json.dumps(o) + "\n")
        proc.stdin.flush()

    send(world.message)
    now, out = SimpleNamespace(nanoseconds=0), []
    told = "TRUTH" in flags
    qv, qw = (20.0 if flag in flags else 1.0 for flag in ("QUICK", "SPIN"))
    s = SimpleNamespace(
        kp=1.0, holonomic=False, max_speed=0.46, max_turn=1.9, goal_tol=0.25, yaw_tol=0.25, pre_turn=True, lookahead_s=0.2,
        tight_follow=False, reverse=True, backing=False, plan=[], facing=[], goal=None, goal_yaw=None,
        active=True, lock=threading.Lock(), behaviour=None, slip_until=-math.inf, footprint=None, outline_guard=False,
        get_clock=lambda: SimpleNamespace(now=lambda: now), speed_cap=lambda x, y: None,
        at=Brain.at, on_path=Brain.on_path, heading_ahead=Brain.heading_ahead, publish_cmd=lambda *v: out.append(v),
        guarded=lambda pose, *v: v, foresee=True, accel=A, turn_accel=B, radius=0.22, map_msg=world, wall_cells=(world, world.cells),
    )  # fmt: skip
    s.foreseen, tracks = lambda pose, plan: Brain.foreseen(s, pose, plan), []
    for f in flags:
        if f[0] == "@":  # the follower's own, @lookahead_s=0.4
            name, value = f[1:].split("=")
            setattr(s, name, float(value))
    x, y, h, v, w = *tb3_compare.START, 0.0, 0.0, 0.0
    off = [0.0, 0.0, 0.0]
    cmd, waiting = (0.0, 0.0), []
    s.pose = lambda: (x + off[0], y + off[1], h + off[2])
    n, last_plan, rows = 0, -9.0, []
    legs = tb3_compare.PEOPLE_GOALS[:legs]
    every = {k: round(k / DT) for k in (scan_s, CONTROL_S)}
    # The pose wanders as fast whatever the laser's rate.
    f = scan_s / SCAN_S
    keep, wander = 0.98**f, math.sqrt(f)
    # The people stand, and the tracker sees them, for 5 s before the first goal, as in Gazebo.
    n0 = round(5.0 / DT)
    for gx, gy, gyaw in [(None, None, None), *legs]:
        s.goal, s.goal_yaw, s.plan = (None if gx is None else (gx, gy)), gyaw, []
        waiting, last_plan = [], -9.0
        send({"goal": None if gx is None else [gx, gy, gyaw]})
        start, touch, path, near, turns, events, risks = n, 0.0, 0.0, 9.0, 0, [], []
        while True:
            t = n * DT
            now.nanoseconds = t * 1e9
            people = [on_lane(k, walked[k]) for k in range(3)]
            if n % every[scan_s] == 0:
                off = [keep * o + noise.normal(0.0, q * wander) for o, q in zip(off, (0.007, 0.007, 0.003))]
                ask = s.goal is not None and t - last_plan >= REPLAN_S - 1e-6
                px, py, ph = s.pose()
                known = {"people": [[qx, qy, WALK * ux * (s.goal is not None), WALK * uy * (s.goal is not None)]
                                    for qx, qy, ux, uy in people]} if told else {}
                send({**known, "t": t, "x": px, "y": py, "yaw": ph, "vx": v * math.cos(ph), "vy": v * math.sin(ph), "plan": ask,
                      "angle_min": 0.0, "angle_increment": 6.28 / 359, "range_max": 20.0,
                      "ranges": world.scan((x, y, h), [c for k in range(3) for c in seen(people[k], walked[k], shins)], noise)})
                reply = json.loads(proc.stdout.readline())
                tracks = reply.get("tracks", []) if not told else known["people"]
                s.people = (t, [q[:4] for q in tracks])
                if ask:
                    last_plan = t
                    risks.append(reply.get("plan_risk", 1.0))
                    waiting = [(t + 0.01 + 1e-3 * reply.get("plan_ms", 0.0), reply.get("plan", []))]
            if waiting and t >= waiting[0][0]:
                s.plan = waiting.pop(0)[1]
            if n % every[CONTROL_S] == 0:
                before = cmd[0]
                s.twist, s.turning = (v, 0.0), w
                Brain.control(s)
                cmd = out.pop()[::2]
                turns += before * cmd[0] < 0
            v += max(-A * qv * DT, min(A * qv * DT, max(-V, min(V, cmd[0])) - v))
            w += max(-B * qw * DT, min(B * qw * DT, max(-W, min(W, cmd[1])) - w))
            h = wrap(h + w * DT)
            nx, ny = x + v * math.cos(h) * DT, y + v * math.sin(h) * DT
            if world.clear(nx, ny) >= 0.2 or world.clear(nx, ny) > world.clear(x, y):
                x, y, path = nx, ny, path + abs(v) * DT
            for k, (qx, qy, ux, uy) in enumerate(people):
                d = math.hypot(x - qx, y - qy)
                stands = d < give_way and (x - qx) * ux + (y - qy) * uy > d * math.cos(math.radians(70.0))
                if resting[k] > 0.0:
                    resting[k] -= DT
                elif s.goal is not None and not stands:
                    ends = int(walked[k] / 4.0)
                    walked[k] += WALK * DT
                    if rest and int(walked[k] / 4.0) > ends:
                        resting[k] = rests.uniform(0.0, rest)
                near = min(near, d)
                if d < TOUCH and touch == 0.0 and s.goal is not None:
                    length, gone = 4.0, walked[k] % 4.0
                    tr = min(tracks, key=lambda q: math.hypot(q[0] - qx, q[1] - qy), default=None)
                    events.append({"t": round((n - start) * DT, 1), "robot": [round(x, 2), round(y, 2)], "v": round(v, 2),
                                   "person": [k, round(qx, 2), round(qy, 2)], "since_turn": round(gone / WALK, 1),
                                   "track_off": tr and [round(tr[0] - qx, 2), round(tr[1] - qy, 2)],
                                   "track_v": tr and [round(tr[2], 2), round(tr[3], 2)], "true_v": [WALK * ux, WALK * uy],
                                   "risk": [round(q, 2) for q in risks[-6:]]})
                touch += DT * (d < TOUCH)
            n += 1
            if s.goal is None:
                if n >= n0:
                    break
                continue
            px, py, ph = s.pose()
            there = math.hypot(px - gx, py - gy) <= 0.25 and abs(wrap(gyaw - ph)) <= 0.25
            if there or (n - start) * DT > 120.0:
                rows.append({"time": (n - start) * DT, "touch": round(touch, 2), "path": path, "near": near, "there": there,
                             "turns": turns, "events": events})
                break
    proc.stdin.close()
    proc.wait()
    return rows


def main():
    args = sys.argv[1:]

    def flag(name, default):
        return type(default)(args[args.index(name) + 1]) if name in args else default

    runs, jobs, legs, give_way = flag("--runs", 24), flag("--jobs", 3), flag("--legs", 5), flag("--give-way", 0.0)
    first, rest = flag("--first", 0), flag("--rest", 0.0)
    scan_hz = flag("--scan-hz", 1.0 / SCAN_S)
    world, base = World(), default_args()
    sets = [a.split("=", 1) for a in args if re.match(r"^\w+=", a)]
    print(f"{'':14}{'there':>8}{'time':>8}{'path':>7}{'leg 1 touched':>15}{'legs touched':>14}{'touching':>10}{'back/forth':>11}")
    got = {}
    with ProcessPoolExecutor(jobs) as pool:
        asked = {name: [pool.submit(drive, world, own.split() + base, k, legs, give_way, rest, 1.0 / scan_hz, "--shins" in args) for k in range(first, first + runs)] for name, own in sets}
        for name, _ in sets:
            rs = got[name] = [f.result() for f in asked[name]]
            rows = [r for one in rs for r in one]
            print(f"{name:14}{sum(r['there'] for r in rows):>4}/{len(rows):<3}{sum(r['time'] for r in rows) / runs:>7.1f}s"
                  f"{sum(r['path'] for r in rows) / runs:>6.1f}m{sum(one[0]['touch'] > 0 for one in rs):>10}/{runs:<4}"
                  f"{sum(r['touch'] > 0 for r in rows):>9}/{len(rows):<4}{sum(r['touch'] for r in rows) / runs:>8.2f}s"
                  f"{sum(r['turns'] for r in rows) / runs:>10.1f}", flush=True)
    if out := flag("--out", ""):
        json.dump(got, open(out, "w"))


if __name__ == "__main__":
    main()
