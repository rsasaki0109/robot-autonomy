#!/usr/bin/env python3
"""The live demo's "Stairs to a loft" with the real Nav2 (ROS 2 Jazzy).

The room, the people and the scoring are those of `loft` in robot-navigation's
web/www/sim.js: a 14 x 8 m room, a loft 1 m up over one corner, railed, five
0.2 m steps up to it, four people walking to and fro, on the stairs too. The
base stands in for a quadruped: it goes where /cmd_vel says, up the steps as
well, at the same speed as on the flat, and only not through walls and over
edges. Its laser is 0.3 m over the ground under it and tilts with the slope
it stands on, so that on the stairs it looks along them.

    python3.12 scripts/ros2/stairs_nav2.py MAP OUT.jsonl [starts, 20 [first, 0]]

with Nav2 up (scripts/nav2_thor_params.py --radius 0.3, navigation_launch.py).
MAP is what Nav2 is told of the room:
    seen    what the laser sees from the floor: the stairs and the loft walls
    drawn   by hand: stairs and loft free, their edges and rails walls
Start k has the people 1.7 k s further on their ways than the demo's start.
STAIRS_TRACE=DIR keeps each run's way; STAIRS_NOBODY=1 leaves the people out.
"""

import json
import math
import os
import sys
import threading

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav2_thor as base  # noqa: E402
from nav2_thor import DT, Sim, stamp  # noqa: E402

W, H, CELL, LOFT = 14.0, 8.0, 0.1, 1.0
RADIUS, TALL, LASER = 0.3, 0.5, 0.3
PERSON_R, PERSON_TALL = 0.25, 1.7
START, GOAL = (1.1, 1.5, 0.0), (12.5, 6.9)
MAX_S = 90.0
APART_S = 1.7
PEOPLE = [  # from, to, m/s, how far along at the demo's start
    ((12.6, 5.7), (4.2, 5.7), 0.8, 0.15), ((3.4, 7.2), (3.4, 0.8), 0.9, 0.3),
    ((12.8, 1.0), (7.2, 3.6), 0.9, 0.5), ((13.2, 5.2), (10.2, 7.4), 0.6, 0.2)]


def ground(x, y):
    """The floor's height, the steps as the slope they are walked as."""
    if x >= 9 and y >= 4.4:
        return LOFT
    if 6.5 <= x < 9 and 5.0 <= y < 6.4:
        return (x - 6.5) / 2.5 * LOFT
    return 0.0


def heights():
    """The top of what stands in each cell."""
    top = np.zeros((round(H / CELL), round(W / CELL)))

    def box(x0, y0, x1, y1, z):
        top[round(y0 / CELL):round(y1 / CELL), round(x0 / CELL):round(x1 / CELL)] = z

    box(9, 4.5, W, H, LOFT)
    for k in range(5):
        box(6.5 + 0.5 * k, 5.0, 7.0 + 0.5 * k, 6.4, 0.2 * (k + 1))
    for r in ((9, 4.4, W, 4.5), (9, 4.5, 9.1, 5.0), (9, 6.4, 9.1, H)):
        box(*r, LOFT + 1)
    for r in ((0, 0, W, 0.1), (0, H - 0.1, W, H), (0, 0, 0.1, H), (W - 0.1, 0, W, H)):
        box(*r, 2.6)
    return top


TOP = heights()


def told(how):
    """The map given to Nav2: True where it is not to go."""
    occ = TOP > LASER
    if how == "drawn":
        occ = TOP > LOFT + 0.5
        occ[49, 65:90] = occ[64, 65:90] = True
    return occ


def people_at():
    """Everyone's place, every 1/30 s, as sim.js steps them."""
    s, way, wait, out = [p[3] for p in PEOPLE], [1] * 4, [0.0] * 4, []
    while True:
        out.append([(a[0] + (b[0] - a[0]) * s[i], a[1] + (b[1] - a[1]) * s[i]) for i, (a, b, _, _) in enumerate(PEOPLE)])
        if len(out) > 30 * 250:
            return out
        for i, (a, b, v, _) in enumerate(PEOPLE):
            if wait[i] > 0:
                wait[i] -= 1 / 30
                continue
            s[i] += way[i] * v / 30 / math.dist(a, b)
            if not 0 < s[i] < 1:
                s[i], way[i], wait[i] = min(1.0, max(0.0, s[i])), -way[i], 0.8


def stands(x, y):
    """Whether the robot can be there: nothing in its body, no edge under it."""
    g, lo, hi = ground(x, y), 9.0, 0.0
    n = math.ceil(RADIUS / CELL)
    ci, cj = int(x / CELL), int(y / CELL)
    for j in range(cj - n, cj + n + 1):
        for i in range(ci - n, ci + n + 1):
            cx, cy = (i + 0.5) * CELL, (j + 0.5) * CELL
            if math.hypot(cx - x, cy - y) > RADIUS:
                continue
            if not (0 <= i < TOP.shape[1] and 0 <= j < TOP.shape[0]):
                return False
            q = ground(cx, cy)
            lo, hi = min(lo, q), max(hi, q)
            if TOP[j, i] > q + 0.25 and TOP[j, i] > g + 0.05:
                return False
    return hi - lo <= 0.35


def gap(x, y, p):
    """From the robot to a person, m, < 0 touching; far on another level."""
    rz, pz = ground(x, y), ground(*p)
    if pz > rz + TALL + 0.05 or rz > pz + PERSON_TALL:
        return math.inf
    return math.hypot(p[0] - x, p[1] - y) - RADIUS - PERSON_R


class Stairs(Sim):
    bumps = 0

    def scan(self, people):
        x, y, yaw = self.pose
        n = base.BEAMS
        a = yaw + np.linspace(-math.pi, math.pi, n, endpoint=False)
        d = np.stack([np.cos(a), np.sin(a)], axis=1)
        # The slope it stands on, over the length of its body.
        gx = (ground(x + 0.3, y) - ground(x - 0.3, y)) / 0.6
        gx = gx if abs(gx) < 0.5 else 0.0
        steps = np.arange(0.02, base.RANGE_MAX, 0.02)
        px, py = x + d[:, :1] * steps, y + d[:, 1:] * steps
        z = ground(x, y) + LASER + gx * d[:, :1] * steps
        i, j = np.floor(px / CELL).astype(int), np.floor(py / CELL).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < TOP.shape[1]) & (j < TOP.shape[0])
        hit = ~inside
        hit[inside] = TOP[j[inside], i[inside]] > z[inside]
        for p in people:
            g = ground(*p)
            hit |= (np.hypot(px - p[0], py - p[1]) < PERSON_R) & (z > g) & (z < g + PERSON_TALL)
        hit |= z <= 0
        return np.where(hit.any(axis=1), steps[hit.argmax(axis=1)], base.RANGE_MAX)

    def step(self, people):
        was = self.pose
        super().step(people)
        if not stands(*self.pose[:2]):
            self.bumps += 1
            self.pose = [was[0], was[1], self.pose[2]]

    def tell(self, occ):
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = stamp(self.t)
        m.info.resolution = CELL
        m.info.height, m.info.width = occ.shape
        m.info.origin.orientation.w = 1.0
        m.data = [100 if o else 0 for o in occ.flatten()]
        self.map_pub.publish(m)
        self.walls = True  # there is something to scan


def run(sim, k, ways):
    who = lambda t: ways[min(len(ways) - 1, round((k * APART_S + t) * 30))]  # noqa: E731
    sim.pose = list(START)
    with sim.lock:
        sim.cmd = (0.0, 0.0)
        sim.plan = []
    for cl in sim.clear:
        cl.call_async(ClearEntireCostmap.Request())
    for _ in range(40):
        sim.step(who(0))
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = stamp(sim.t)
    goal.pose.pose.position.x, goal.pose.pose.position.y = GOAL
    goal.pose.pose.orientation.w = 1.0
    fut = sim.nav.send_goal_async(goal)
    while not fut.done():
        sim.step(who(0))
    res = fut.result().get_result_async()
    t0, sim.bumps, touching, contacts, closest, trace, status, planned = sim.t, 0, False, 0, math.inf, [], None, False
    top = 0.0
    while sim.t - t0 < MAX_S:
        t = sim.t - t0
        people = who(t)
        x, y, yaw = sim.pose
        g = min((gap(x, y, p) for p in people), default=math.inf)
        closest = min(closest, g)
        contacts += g < 0 and not touching
        touching = g < 0
        top = max(top, ground(x, y))
        with sim.lock:
            plan = list(sim.plan)
        planned |= bool(plan)
        if len(trace) <= t / 0.1 + 1e-6:
            trace.append([round(t, 2), round(x, 3), round(y, 3), round(yaw, 3), [[round(a, 2), round(b, 2)] for a, b in plan[::4]]])
        if res.done():
            status = res.result().status
            break
        sim.step(people)
    if status is None:
        fut.result().cancel_goal_async()
    for _ in range(20):
        sim.step(who(sim.t - t0))
    x, y, _ = sim.pose
    r = {"start": k, "there": status == GoalStatus.STATUS_SUCCEEDED and math.dist((x, y), GOAL) < 0.5, "status": status,
         "time_s": round(trace[-1][0], 1), "contacts": contacts, "closest_m": round(closest, 3) if closest < 99 else None, "planned": planned,
         "end": [round(x, 2), round(y, 2)], "highest_m": round(top, 2), "held_by_walls_s": round(sim.bumps * DT, 1)}
    if os.environ.get("STAIRS_TRACE"):
        with open(os.path.join(os.environ["STAIRS_TRACE"], f"{os.path.basename(sys.argv[2])}.{k}"), "w") as f:
            json.dump({**r, "trace": trace}, f)
    return r


def main():
    how, out, n = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 20
    first = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    rclpy.init()
    sim = Stairs()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(sim)
    threading.Thread(target=ex.spin, daemon=True).start()
    sim.pose = list(START)
    sim.tell(told(how))
    while not sim.nav.wait_for_server(timeout_sec=0.0):
        sim.step([])
    for _ in range(60):
        sim.step([])
    ways = [()] if os.environ.get("STAIRS_NOBODY") else people_at()
    with open(out, "w") as f:
        for k in range(first, n):
            r = run(sim, k, ways)
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(json.dumps(r), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
