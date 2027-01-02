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
STAIRS_LIDAR=mid360 (with NAV2_CLOUD=1) has a Livox Mid-360 on its back in
place of the level laser: a cloud on utlidar/cloud, 4000 points ten times a
second (of its 20,000), 360 by -7 to 52 degrees, nose down by 13, the body
tilting with the slope in TF too, half a degree off. STAIRS_GROUND=FILE writes
the ground's height for nav_brain's --ground, and that is all.
STAIRS_DRIVE=1 has it driven by hand once round both floors among the people,
for the brain's --survey (with N for 1, the people N - 1 s further on); STAIRS_LOST=1 has it take itself to be 2 cm and half
a degree off, anew each time. STAIRS_SPEED=1.0 drives it faster than 0.6 m/s.
STAIRS_ODOM=1 gives no place on the map, only an odometry that drifts as a
legged robot's (`Odometer`; 2: twice as much): where it is on the map is the
node's to say. It is told where it starts, 5 cm and 2 degrees off (exactly
when it is driven: there its own map begins).
STAIRS_WORLD=office, hall or house has other buildings (`stairs_worlds.py`).
STAIRS_LEAP=1 has the odometry leap once in each climb, 2 to 8 s on its way: 0.5
to 4 m and any turn, as if it had been carried, or slipped. With STAIRS_DRIVE it
leaps every 25 s; told that it is lost, who drives it goes back the way it came
until it is not.
STAIRS_HOLE=open has a hole in the floor in each climb, another each time, that
is on no map and leaves a way round it; STAIRS_HOLE=shut one that leaves none.
It falls when one of its feet is over it, and that is the end of the climb.
People turn back before it.
STAIRS_TRACE=DIR keeps each run's way; STAIRS_NOBODY=1 leaves the people out.
"""

import functools
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
if os.environ.get("STAIRS_ODOM"):
    os.environ["NAV2_NO_MAP"] = "1"  # no map -> odom
import nav2_thor as base  # noqa: E402
from nav2_thor import DT, Sim, stamp  # noqa: E402
from stairs_worlds import CELL, WORLDS, hole, kept_off  # noqa: E402

WORLD = WORLDS[os.environ.get("STAIRS_WORLD", "room")]()
RADIUS, TALL, LASER = 0.3, 0.5, 0.3
PERSON_R, PERSON_TALL = 0.25, 1.7
START, GOAL = WORLD.start, WORLD.goal
MAX_S = 90.0
APART_S = 1.7
ground = WORLD.ground
TOP = WORLD.heights()
SEEN = TOP.copy()  # and what the lidar sees: with the hole
HOLE = os.environ.get("STAIRS_HOLE")
FEET = [(0.17, 0.12), (0.17, -0.12), (-0.17, 0.12), (-0.17, -0.12)]
MID360 = os.environ.get("STAIRS_LIDAR") == "mid360"
# STAIRS_POINTS=20000: every one of its points, to see what they cost.
MOUNT, NOSE_DOWN = np.array([0.161, 0.0, 0.123]), math.radians(13)
POINTS, FAR, BODY = int(os.environ.get("STAIRS_POINTS", "4000")), 10.0, 0.3


def turn_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def turn_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# How fast the body turns on its legs (rad/s).
NOD_RPS = 1.0


def stance(yaw, gx, gy=0.0):
    """How the body is turned (its axes as columns) on ground rising gx, gy."""
    up = np.array([-gx, -gy, 1.0])
    up /= np.linalg.norm(up)
    left = np.cross(up, [math.cos(yaw), math.sin(yaw), 0.0])
    left /= np.linalg.norm(left)
    return np.stack([np.cross(left, up), left, up], axis=1)


def quaternion(r):
    """Of a turn by less than half a circle about any axis but the upright."""
    w = math.sqrt(max(0.0, 1 + np.trace(r))) / 2
    if w < 1e-3:  # facing back
        x, y = math.sqrt(max(0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, math.sqrt(max(0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
        z = math.sqrt(max(0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
        return math.copysign(x, r[0, 2] + r[2, 0]), math.copysign(y, r[1, 2] + r[2, 1]), z, 0.0
    return (r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w), w


def inside_any(q, people):
    """Whether each point is in the building (or out of it), or in someone."""
    i, j = np.floor(q[..., 0] / CELL).astype(int), np.floor(q[..., 1] / CELL).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < TOP.shape[1]) & (j < TOP.shape[0])
    hit = ~ok
    hit[ok] |= SEEN[j[ok], i[ok]] >= q[..., 2][ok]
    for p in people:
        g = ground(*p)
        hit |= (np.hypot(q[..., 0] - p[0], q[..., 1] - p[1]) < PERSON_R) & (q[..., 2] > g) & (q[..., 2] < g + PERSON_TALL)
    return hit


def told(how):
    """The map given to Nav2: True where it is not to go."""
    occ = TOP > LASER
    if how == "drawn":
        occ = TOP > WORLD.loft + 0.5
        # The sides of the steps.
        x0, y0, x1, y1 = (round(v / CELL) for v in WORLD.flight[:4])
        if WORLD.flight[4].endswith("x"):
            occ[y0 - 1, x0:x1] = occ[y1, x0:x1] = True
        else:
            occ[y0:y1, x0 - 1] = occ[y0:y1, x1] = True
    return occ


def people_at(people=WORLD.people):
    """Everyone's place, every 1/30 s, as sim.js steps them."""
    n = len(people)
    s, way, wait, out = [p[3] for p in people], [1] * n, [0.0] * n, []
    while True:
        out.append([(a[0] + (b[0] - a[0]) * s[i], a[1] + (b[1] - a[1]) * s[i]) for i, (a, b, _, _) in enumerate(people)])
        if len(out) > 30 * 900:  # as far as start 400 and what follows it
            return out
        for i, (a, b, v, _) in enumerate(people):
            if wait[i] > 0:
                wait[i] -= 1 / 30
                continue
            s[i] += way[i] * v / 30 / math.dist(a, b)
            if not 0 < s[i] < 1:
                s[i], way[i], wait[i] = min(1.0, max(0.0, s[i])), -way[i], 0.8


@functools.cache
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


def dig(k):
    """Start k's hole, for the lidar; `None` without STAIRS_HOLE."""
    SEEN[:] = TOP
    if not HOLE:
        return None
    x0, y0, x1, y1, deep = made = hole(WORLD, TOP, stands, k, HOLE == "shut")
    SEEN[round(y0 / CELL):round(y1 / CELL), round(x0 / CELL):round(x1 / CELL)] -= deep
    return made


def falls(x, y, yaw, made):
    """Whether one of its feet is over the hole."""
    c, s = math.cos(yaw), math.sin(yaw)
    feet = [(x + c * a - s * b, y + s * a + c * b) for a, b in FEET]
    return bool(made) and any(made[0] < a < made[2] and made[1] < b < made[3] for a, b in feet)


def gap(x, y, p):
    """From the robot to a person, m, < 0 touching; far on another level."""
    rz, pz = ground(x, y), ground(*p)
    if pz > rz + TALL + 0.05 or rz > pz + PERSON_TALL:
        return math.inf
    return math.hypot(p[0] - x, p[1] - y) - RADIUS - PERSON_R


class Pace:
    """`time` for `nav2_thor`: sleeps till a step is over, however long it took
    to work out, so that the brain gets no more time than it would have."""

    due = 0.0

    def sleep(self, s):
        now = time.monotonic()
        self.due = max(self.due + s, now - 0.2)
        time.sleep(max(0.0, self.due - now))


class Odometer:
    """What the robot's legs and gyro make of its way: each run too long or
    short by some 3 %, sideways by 2 %, turns by 1 %, a gyro 1 degree a minute
    off, and as much at random; all times STAIRS_ODOM."""

    def __init__(self, rng):
        self.rng, self.much = rng, float(os.environ["STAIRS_ODOM"])
        self.at, self.was = [0.0, 0.0, 0.0], None
        self.off = np.zeros(4)

    def start(self):
        """Another run, from wherever it has been put."""
        self.was = None
        self.off = self.rng.normal(0, 1, 4) * (0.03, 0.02, 0.01, math.radians(1) / 60) * self.much

    def moved(self, x, y, yaw):
        if self.was:
            wx, wy, wyaw = self.was
            c, s = math.cos(wyaw), math.sin(wyaw)
            dx, dy = c * (x - wx) + s * (y - wy), -s * (x - wx) + c * (y - wy)
            turn = (yaw - wyaw + math.pi) % (2 * math.pi) - math.pi
            far = math.hypot(dx, dy)
            some = self.rng.normal(0, 1, 3) * math.sqrt(far) * self.much
            dx, dy = dx * (1 + self.off[0]) + 0.02 * some[0], dy + self.off[1] * dx + 0.02 * some[1]
            turn = turn * (1 + self.off[2]) + self.off[3] * DT + math.radians(0.5) * some[2]
            ox, oy, oyaw = self.at
            c, s = math.cos(oyaw), math.sin(oyaw)
            self.at = [ox + c * dx - s * dy, oy + s * dx + c * dy, oyaw + turn]
        self.was = (x, y, yaw)
        return self.at

    def leap(self, far, way, turn):
        self.at = [self.at[0] + far * math.cos(way), self.at[1] + far * math.sin(way), self.at[2] + turn]


class Leaning:
    """What tells TF where the body is: on the ground under it, on its slope."""

    def __init__(self, sim, to):
        self.sim, self.to = sim, to

    def sendTransform(self, tf):
        x, y, yaw = self.sim.pose
        gx, gy = self.sim.slope()
        r = stance(yaw, gx, gy) @ turn_y(self.sim.nod)
        tf.transform.translation.z = ground(x, y) + BODY
        q = tf.transform.rotation
        if self.sim.odometer:
            # The body leans as it does: only its place and heading drift.
            x, y, drifted = self.sim.odometer.moved(x, y, yaw)
            tf.transform.translation.x, tf.transform.translation.y = x, y
            r = turn_z(drifted - yaw) @ r
        if os.environ.get("STAIRS_LOST"):
            dx, dy, turn = self.sim.rng.normal(0, 1, 3) * (0.02, 0.02, math.radians(0.5))
            tf.transform.translation.x += dx
            tf.transform.translation.y += dy
            r = stance(yaw + turn, gx, gy) @ turn_y(self.sim.nod)
        q.x, q.y, q.z, q.w = (float(v) for v in quaternion(r))
        self.to.sendTransform(tf)


class Stairs(Sim):
    bumps = 0
    scans = 0
    odometer = None
    nod = asked = 0.0  # how far its nose is down on its legs, and is to be (rad)

    def __init__(self):
        super().__init__()
        if not MID360:
            return
        base.time = Pace()
        self.rng = np.random.default_rng(1)
        if os.environ.get("STAIRS_ODOM"):
            self.odometer = Odometer(self.rng)
            # Where the node says it is, against where it was then.
            self.were, self.off, self.ways_off, self.is_lost = {}, [], [], False
            self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_place, 100)
        self.create_subscription(Pose, "body_pose", self.on_body, 10)
        self.tf = Leaning(self, self.tf)
        self.mount = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "base_link", "livox_frame"
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = MOUNT.tolist()
        q.x, q.y, q.z, q.w = (float(v) for v in quaternion(turn_y(NOSE_DOWN)))
        self.mount.sendTransform(tf)

    def on_place(self, m):
        x, y, yaw = self.were.get(m.header.stamp.sec * 1000 + round(m.header.stamp.nanosec * 1e-6), (None,) * 3)
        if x is not None:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            turn = (2 * math.atan2(q.z, q.w) - yaw + math.pi) % (2 * math.pi) - math.pi
            self.off.append((math.hypot(p.x - x, p.y - y), abs(math.degrees(turn))))
            # As unsure as the node says it is when it is lost.
            self.is_lost = m.pose.covariance[0] > 1.0
            self.ways_off.append((round(self.t, 2), x, y, yaw, p.x - x, p.y - y, math.degrees(turn)))

    def lost(self):
        """How far off its place was, m and degrees: median and most."""
        off = np.array(self.off or [(math.nan, math.nan)])
        return {"off_m": np.round(np.median(off, axis=0), 3).tolist(), "most_off_m": np.round(off.max(axis=0), 3).tolist()}

    def astray(self, since):
        """Since a leap: how long till its place was right for good, and how far it went before that."""
        after = [w for w in self.ways_off if w[0] >= since]
        wrong = [k for k, w in enumerate(after) if math.hypot(w[4], w[5]) > 0.3 or abs(w[6]) > 6]
        last = wrong[-1] + 1 if wrong else 0
        went = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(after[:last], after[1:last + 1]))
        return {"astray_s": round(after[min(last, len(after) - 1)][0] - since, 1) if after else None, "found": last < len(after), "astray_m": round(went, 2)}

    def put(self, off=(0.0, 0.0, 0.0)):
        """At the start, and told so, by as much off."""
        self.pose = list(START)
        if self.odometer:
            self.odometer.start()
            self.step([])
            self.step([])
            self.pose = [a + b for a, b in zip(START, off)]
            self.initial_pose()
            self.pose = list(START)

    def slope(self):
        x, y, _ = self.pose
        gx = (ground(x + 0.3, y) - ground(x - 0.3, y)) / 0.6
        gy = (ground(x, y + 0.3) - ground(x, y - 0.3)) / 0.6 if WORLD.flight[4] == "+y" else 0.0
        return (gx if abs(gx) < 0.5 else 0.0), (gy if abs(gy) < 0.5 else 0.0)

    def cloud(self, ranges, t):
        if not MID360:
            return super().cloud(ranges, t)
        x, y, yaw = self.pose
        k = np.arange(POINTS) + self.scans * POINTS
        self.scans += 1
        turn = 2 * math.pi * (k * 0.7548776662466927 % 1)
        up = np.radians(-7 + 59 * (k * 0.5698402909980533 % 1))
        beams = np.stack([np.cos(up) * np.cos(turn), np.cos(up) * np.sin(turn), np.sin(up)], axis=1)
        gx, gy = self.slope()
        off = self.rng.normal(0, 0.009, 2)
        body = stance(yaw, gx + off[0], gy + off[1]) @ turn_y(self.nod)
        d = beams @ (body @ turn_y(NOSE_DOWN)).T
        eye = np.array([x, y, ground(x, y) + BODY]) + body @ MOUNT
        # Along each to within 5 cm, then to 1 cm.
        rough = np.arange(0.1, FAR, 0.05)
        hit = inside_any(eye + d[:, None] * rough[None, :, None], self.people)
        some = hit.any(axis=1)
        beams, d, r = beams[some], d[some], rough[hit[some].argmax(axis=1)]
        fine = np.arange(-0.04, 0.001, 0.01)
        hit = inside_any(eye + d[:, None] * (r[:, None] + fine)[..., None], self.people)
        r = r + fine[hit.argmax(axis=1)] + self.rng.normal(0, 0.02, len(r))
        pts = (beams * r[:, None]).astype(np.float32)
        c = PointCloud2()
        c.header.stamp, c.header.frame_id = stamp(t), "livox_frame"
        c.height, c.width = 1, len(pts)
        c.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        c.is_bigendian, c.point_step, c.row_step, c.is_dense = False, 12, 12 * len(pts), True
        c.data = pts.tobytes()
        return c

    def publish(self, people):
        self.people = people
        if self.odometer:
            # Its heading as seen from above, as TF's is: on a slope not quite the way it goes.
            ahead = stance(self.pose[2], *self.slope())[:, 0]
            self.were[round(self.t * 1000)] = (*self.pose[:2], math.atan2(ahead[1], ahead[0]))
        # A cloud every other step: ten a second.
        self.steps = getattr(self, "steps", 0) + 1
        walls, self.walls = self.walls, None if MID360 and self.steps % 2 else self.walls
        super().publish(people)
        self.walls = walls

    def scan(self, people):
        if MID360:
            return None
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

    def on_body(self, msg):
        self.asked = 2 * math.atan2(msg.orientation.y, msg.orientation.w)

    def step(self, people):
        was = self.pose
        self.nod += max(-NOD_RPS * DT, min(NOD_RPS * DT, self.asked - self.nod))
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
    made, fell = dig(k), False
    if made and not os.environ.get("STAIRS_NOBODY"):
        ways = people_at(kept_off(WORLD.people, made))
    with sim.lock:
        sim.cmd = (0.0, 0.0)
        sim.plan = []
    if sim.odometer:
        sim.rng = sim.odometer.rng = np.random.default_rng(1000 + k)
        sim.put(sim.rng.normal(0, 1, 3) * (0.05, 0.05, math.radians(2)))
    sim.pose = list(START)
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
    if sim.odometer:
        sim.off = []
    t0, sim.bumps, touching, contacts, closest, trace, status, planned = sim.t, 0, False, 0, math.inf, [], None, False
    top = 0.0
    chance = np.random.default_rng(5000 + k)
    leap_s, (leap_m, way, turn) = chance.uniform(2, 8), chance.uniform((0.5, -math.pi, -math.pi), (4, math.pi, math.pi))
    leapt = None
    while sim.t - t0 < MAX_S:
        t = sim.t - t0
        if os.environ.get("STAIRS_LEAP") and leapt is None and t >= leap_s:
            leapt = sim.t
            sim.odometer.leap(leap_m, way, turn)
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
        if falls(x, y, yaw, made):
            fell = True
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
    if made:
        r |= {"hole": made, "fell": fell}
    if sim.odometer:
        r |= sim.lost()
    if leapt:
        r |= sim.astray(leapt)
    if os.environ.get("STAIRS_TRACE"):
        with open(os.path.join(os.environ["STAIRS_TRACE"], f"{os.path.basename(sys.argv[2])}.{k}"), "w") as f:
            json.dump({**r, "trace": trace, "t0": t0, "place": getattr(sim, "ways_off", [])}, f)
    return r


def drive(sim, ways):
    """Along the building's route, waiting for who is in the way."""
    late, speed = float(os.environ["STAIRS_DRIVE"]) - 1, float(os.environ.get("STAIRS_SPEED", "0.6"))
    sim.rng = np.random.default_rng(round(late) + 1)
    if sim.odometer:
        sim.odometer.rng = sim.rng
        sim.put()
    t0, (x, y, yaw) = sim.t, START
    chance = np.random.default_rng(7000 + round(late))
    leaps, been, back, lost_s = [], [], 0, 0.0
    next_leap = 15.0 if os.environ.get("STAIRS_LEAP") else math.inf

    def go_back():
        """Told that it is lost, the way it came, till it is back on its map, and on from where it turned."""
        nonlocal back, lost_s
        while sim.is_lost or back:
            lost_s += DT * sim.is_lost
            back = min(back + 1, len(been) - 1) if sim.is_lost else back - 1
            sim.pose = list(been[-1 - back])
            sim.step(ways[min(len(ways) - 1, round((sim.t - t0 + late) * 30))])
            if sim.t - t0 > 400:
                raise SystemExit("it stays lost")

    for bx, by in WORLD.route:
        while math.hypot(bx - x, by - y) > 0.02:
            people = ways[min(len(ways) - 1, round((sim.t - t0 + late) * 30))]
            way = math.atan2(by - y, bx - x)
            off = (way - yaw + math.pi) % (2 * math.pi) - math.pi
            yaw += max(-1.0 * DT, min(1.0 * DT, off))
            ahead = (x + 0.4 * math.cos(way), y + 0.4 * math.sin(way))
            if abs(off) < 0.3 and all(math.dist(ahead, p) > 0.7 for p in people):
                go = min(speed * DT, math.hypot(bx - x, by - y))
                x, y = x + go * math.cos(way), y + go * math.sin(way)
            sim.step(people)
            sim.pose = [x, y, yaw]
            been.append((x, y, yaw))
            if len(been) * DT > next_leap:
                next_leap += 25
                leap_m, way, turn = chance.uniform((0.5, -math.pi, -math.pi), (4, math.pi, math.pi))
                sim.odometer.leap(leap_m, way, turn)
                leaps.append([round(sim.t, 2), round(leap_m, 1), round(math.degrees(turn))])
            if leaps:
                go_back()
            if sim.t - t0 > 400:
                raise SystemExit("the way stays shut")
    lost = sim.lost() if sim.odometer else {}
    if leaps:
        lost |= {"leaps": leaps, "lost_s": round(lost_s, 1), "end_off_m": round(math.hypot(*sim.ways_off[-1][4:6]), 3)}
    print(json.dumps({"driven_s": round(sim.t - t0, 1), **lost}), flush=True)


def main():
    how, out, n = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 20
    first = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    if path := os.environ.get("STAIRS_GROUND"):
        with open(path, "w") as f:
            f.write(f"# origin: 0 0\n{TOP.shape[1]} {TOP.shape[0]} {CELL}\n")
            f.writelines(" ".join(f"{z:g}" for z in row) + "\n" for row in TOP)
        return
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
    if os.environ.get("STAIRS_DRIVE"):
        drive(sim, ways)
        rclpy.shutdown()
        return
    with open(out, "w") as f:
        for k in range(first, n):
            r = run(sim, k, ways)
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(json.dumps(r), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
