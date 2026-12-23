#!/usr/bin/env python3
"""Hold the Rust node's sums (`ros2/brain_node`) against `brain_node.py`'s,
on made-up cases: the velocity that follows a plan (every mode, with the
outline guard on some), the command that does best played forward, and the pose at which a scan fits a map.

    cargo build --release --manifest-path ros2/brain_node/Cargo.toml --example worked_out
    python3.12 scripts/ros2/brain_node_check.py ros2/brain_node/target/release/examples/worked_out
"""

import json
import math
import os
import random
import subprocess
import sys
import threading
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from brain_node import Brain, padded  # noqa: E402
from foresee import Walls, foresee  # noqa: E402
from relocalise import Relocaliser, scan_points  # noqa: E402

rng = random.Random(1)


def follow_case():
    x, y, h, t = 0.0, 0.0, rng.uniform(-3.1, 3.1), 0.0
    speed = rng.choice([0.0, 0.3, 0.5, 1.0])
    plan, facing = [], []
    back = rng.random() < 0.3
    for _ in range(rng.choice([2, 8, 31])):
        plan.append([t, x, y])
        facing.append(h + math.pi if back else h)
        if rng.random() < 0.1:
            speed = rng.choice([0.0, 0.3, 0.5, 1.0])
        h += rng.gauss(0, 0.15)
        x, y, t = x + 0.1 * speed * math.cos(h), y + 0.1 * speed * math.sin(h), t + 0.1
    if rng.random() < 0.05:
        plan, facing = [], []
    near = rng.choice(plan) if plan else [0, 0, 0]
    outline = padded([[0.4, 0.15], [-0.4, 0.15], [-0.4, -0.15], [0.4, -0.15]], 0.01) if rng.random() < 0.5 else None
    walls = []
    if outline and rng.random() < 0.7:
        wx, wy, wh = near[1] + rng.uniform(-1, 1), near[2] + rng.uniform(-1, 1), rng.uniform(0, 3)
        walls = [[wx + 0.05 * k * math.cos(wh), wy + 0.05 * k * math.sin(wh)] for k in range(-15, 15)]
    return {
        "kind": "follow", "plan": plan, "facing": facing if outline else [], "outline": outline, "walls": walls,
        "goal": [x, y] if rng.random() < 0.6 else [x + rng.uniform(-2, 2), y + rng.uniform(-2, 2)],
        "goal_yaw": rng.choice([None, rng.uniform(-3.1, 3.1)]),
        "pose": [near[1] + rng.gauss(0, 0.1), near[2] + rng.gauss(0, 0.1), rng.uniform(-3.1, 3.1)],
        "t": near[0] + rng.gauss(0, 0.3), "cap": rng.choice([None, None, 0.2]), "backing": rng.random() < 0.5,
        "kp": 1.0, "holonomic": rng.random() < 0.2, "max_speed": rng.choice([0.5, 1.0]), "max_turn": 1.5,
        "goal_tol": 0.25, "yaw_tol": 0.25, "pre_turn": rng.random() < 0.8, "lookahead_s": rng.choice([0.0, 0.5, 0.8]),
        "tight_follow": rng.random() < 0.5, "reverse": rng.random() < 0.5,
    }  # fmt: skip


def follow_python(c):
    out = []
    now = SimpleNamespace(nanoseconds=c["t"] * 1e9)
    s = SimpleNamespace(
        **{k: c[k] for k in ("kp", "holonomic", "max_speed", "max_turn", "goal_tol", "yaw_tol", "pre_turn", "lookahead_s",
                             "tight_follow", "reverse", "backing", "plan", "facing", "goal", "goal_yaw")},
        foresee=False,
        active=True, lock=threading.Lock(), behaviour=None, slip_until=-math.inf, footprint=c["outline"],
        outline_guard=True, outline_margin=0.05, outline_horizon=0.6, outline_stops=[0] * 4,
        get_clock=lambda: SimpleNamespace(now=lambda: now), pose=lambda: tuple(c["pose"]),
        speed_cap=lambda x, y: c["cap"], at=Brain.at, on_path=Brain.on_path, heading_ahead=Brain.heading_ahead,
        wall_points=lambda: (np.array(c["walls"]).reshape(-1, 2), 0.05), publish_cmd=lambda *v: out.append(v),
    )
    s.guarded = lambda *a: Brain.guarded(s, *a)
    Brain.control(s)
    return {"velocity": out[0], "backing": s.backing}


def ahead_case():
    """A plan as `follow_case`'s, with people and walls about."""
    c = follow_case()
    while not c["plan"]:
        c = follow_case()
    x, y, _ = c["pose"]
    width, origin = 200, [x - rng.uniform(4, 6), y - rng.uniform(4, 6)]
    walls = set()
    for _ in range(rng.randrange(6)):
        i, j = rng.randrange(60, 140), rng.randrange(60, 140)
        walls |= {v * width + u for v in range(j, j + rng.randrange(1, 9)) for u in range(i, i + rng.randrange(1, 9))}
    fast = c["cap"] or c["max_speed"]
    return {
        "kind": "ahead", "plan": c["plan"], "pose": c["pose"], "t": c["t"], "seen": c["t"] - rng.uniform(0, 0.3),
        "moving": [rng.uniform(-fast, fast), rng.uniform(-1.9, 1.9)], "walls": sorted(walls), "width": width, "origin": origin,
        "people": [[x + rng.gauss(0, 1), y + rng.gauss(0, 1), rng.gauss(0, 0.6), rng.gauss(0, 0.6)] for _ in range(rng.randrange(4))],
        "slowest": rng.choice([0.0, -fast]), "fastest": fast, "turn": 1.9, "accel": 1.0, "turn_accel": 2.0, "radius": 0.22,
    }  # fmt: skip


def ahead_python(c):
    walls = Walls([divmod(k, c["width"]) for k in c["walls"]], 0.05, c["origin"])
    return foresee(c["pose"], c["moving"], c["plan"], c["t"], c["people"], walls, c)


def fit_case():
    """A room with boxes in it, scanned from a pose the robot is some way off."""
    w, h = 120, 100
    grid = np.zeros((h, w), bool)
    grid[0], grid[-1], grid[:, 0], grid[:, -1] = True, True, True, True
    for _ in range(5):
        i, j = rng.randrange(10, 100), rng.randrange(10, 80)
        grid[j : j + rng.randrange(2, 12), i : i + rng.randrange(2, 12)] = True
    while True:
        x, y, yaw = rng.uniform(1, 5), rng.uniform(1, 4), rng.uniform(-3, 3)
        if not grid[int(y / 0.05), int(x / 0.05)]:
            break
    laser, n = [-0.06, 0.0, rng.choice([0.0, 0.5])], 240
    lx, ly = x + laser[0] * math.cos(yaw), y + laser[0] * math.sin(yaw)
    ranges = []
    for k in range(n):
        a, r = yaw + laser[2] + k * math.tau / n, 0.0
        while not grid[int((ly + r * math.sin(a)) / 0.05), int((lx + r * math.cos(a)) / 0.05)]:
            r += 0.02
        ranges.append(None if rng.random() < 0.05 else r + rng.gauss(0, 0.01))
    off = rng.choice([0.05, 0.2, 0.6])
    return {
        "kind": "fit", "size": [w, h], "origin": [0.0, 0.0], "walls": np.flatnonzero(grid.ravel()).tolist(),
        "ranges": ranges, "increment": math.tau / n, "laser": laser,
        "pose": [x + rng.uniform(-off, off), y + rng.uniform(-off, off), yaw + rng.uniform(-off, off)],
    }  # fmt: skip


def fit_python(c):
    w, h = c["size"]
    grid = np.zeros(w * h, bool)
    grid[c["walls"]] = True
    rel = Relocaliser(grid.reshape(h, w), 0.05, c["origin"])
    pts = scan_points(c["ranges"], 0.0, c["increment"], c["laser"][:2], laser_yaw=c["laser"][2])
    pose = c["pose"]
    return {"points": len(pts), "fit": rel.fit(pts, pose), "near": rel.search(pts, pose, 0.25, 0.15),
            "wide": rel.search_wide(pts, pose)}


def main():
    follows, fits = [follow_case() for _ in range(4000)], [fit_case() for _ in range(25)]
    looks = [ahead_case() for _ in range(1000)]
    given = "".join(json.dumps(c) + "\n" for c in follows + fits + looks)
    out = subprocess.run([sys.argv[1]], input=given, capture_output=True, text=True, check=True).stdout
    rust = [json.loads(line) for line in out.splitlines()]
    worst, wrong, moving = 0.0, 0, 0
    for c, r in zip(follows, rust):
        p = follow_python(c)
        off = max(abs(a - b) for a, b in zip(p["velocity"], r["velocity"]))
        moving += any(p["velocity"])
        if off > 1e-9 or bool(p["backing"]) != r["backing"]:
            wrong += 1
            if wrong <= 3:
                print("differs:", p, r, {k: v for k, v in c.items() if k not in ("plan", "facing", "walls")})
        else:
            worst = max(worst, off)
    print(f"following: {len(follows) - wrong} of {len(follows)} the same (within {worst:.0e}), {moving} of them moving")
    same = {"near": 0, "wide": 0}
    for c, r in zip(fits, rust[len(follows) :]):
        p = fit_python(c)
        ok = p["points"] == r["points"] and abs(p["fit"] - r["fit"]) < 1e-9
        for k in same:
            (pp, pf), (rp, rf) = p[k], r[k]
            # Of two places a step (1 cm) apart that fit as well, either.
            if ok and math.dist(pp, rp) < 0.015 and abs(pf - rf) < 1e-9:
                same[k] += 1
            else:
                print(f"{k} differs: fit {pf:.3f} {rf:.3f}, {math.dist(pp[:2], rp[:2]):.3f} m apart")
    print(f"scans on the map: near {same['near']}, anywhere {same['wide']} of {len(fits)} the same")
    alike = sum(math.dist(ahead_python(c), r) < 1e-9 for c, r in zip(looks, rust[len(follows) + len(fits) :]))
    print(f"played forward: {alike} of {len(looks)} the same command")
    return wrong > 0 or alike < len(looks) or min(same.values()) < len(fits)


if __name__ == "__main__":
    sys.exit(main())
