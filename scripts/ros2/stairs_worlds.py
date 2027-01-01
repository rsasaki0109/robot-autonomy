"""The buildings `stairs_nav2.py` runs in: STAIRS_WORLD=room (the demo's room
with a loft), office (a corridor of rooms much alike, up six steps to more),
hall (28 by 18 m: its walls out of the lidar's sight from the middle; a stage)
or house (small rooms, doors of 0.9 m, up four steps the other way). And
holes in their floors that are on no map (`hole`)."""

import math
from collections import deque

from dataclasses import dataclass, field

import numpy as np

CELL, WALL = 0.1, 2.6


@dataclass
class World:
    size: tuple
    loft: float  # how high its upper floor is, m
    up: list  # x0, y0, x1, y1 of the upper floor's parts
    flight: tuple  # x0, y0, x1, y1 of the steps, the way they rise ("+x", "-x", "+y"), and how many
    boxes: list  # x0, y0, x1, y1 and the top of whatever stands there
    people: list  # from, to, m/s, how far along at the start
    start: tuple
    goal: tuple
    route: list = field(default_factory=list)  # from the start, as it is driven by hand

    def ground(self, x, y):
        """The floor's height, the steps as the slope they are walked as."""
        if any(x >= x0 and y >= y0 and x < x1 and y < y1 for x0, y0, x1, y1 in self.up):
            return self.loft
        x0, y0, x1, y1, way, _ = self.flight
        if x0 <= x < x1 and y0 <= y < y1:
            along = {"+x": (x - x0) / (x1 - x0), "-x": (x1 - x) / (x1 - x0), "+y": (y - y0) / (y1 - y0)}[way]
            return along * self.loft
        return 0.0

    def heights(self):
        """The top of what stands in each cell."""
        w, h = self.size
        top = np.zeros((round(h / CELL), round(w / CELL)))

        def box(x0, y0, x1, y1, z):
            top[round(y0 / CELL):round(y1 / CELL), round(x0 / CELL):round(x1 / CELL)] = z

        for r in self.up:
            box(*r, self.loft)
        x0, y0, x1, y1, way, n = self.flight
        for k in range(n):
            a, b, z = k / n, (k + 1) / n, self.loft * (k + 1) / n
            if way == "+x":
                box(x0 + a * (x1 - x0), y0, x0 + b * (x1 - x0), y1, z)
            elif way == "-x":
                box(x1 - b * (x1 - x0), y0, x1 - a * (x1 - x0), y1, z)
            else:
                box(x0, y0 + a * (y1 - y0), x1, y0 + b * (y1 - y0), z)
        for r in self.boxes:
            box(*r)
        for r in ((0, 0, w, 0.1), (0, h - 0.1, w, h), (0, 0, 0.1, h), (w - 0.1, 0, w, h)):
            box(*r, WALL)
        return top


def room():
    return World(
        size=(14.0, 8.0), loft=1.0, up=[(9, 4.4, 99, 99)], flight=(6.5, 5.0, 9.0, 6.4, "+x", 5),
        boxes=[(9, 4.4, 14, 4.5, 2.0), (9, 4.5, 9.1, 5.0, 2.0), (9, 6.4, 9.1, 8, 2.0)],
        people=[((12.6, 5.7), (4.2, 5.7), 0.8, 0.15), ((3.4, 7.2), (3.4, 0.8), 0.9, 0.3),
                ((12.8, 1.0), (7.2, 3.6), 0.9, 0.5), ((13.2, 5.2), (10.2, 7.4), 0.6, 0.2)],
        start=(1.1, 1.5, 0.0), goal=(12.5, 6.9),
        route=[(5.5, 1.5), (12.5, 1.5), (12.5, 3.2), (6.0, 3.2), (1.5, 6.5), (5.0, 7.0), (5.5, 5.7), (9.8, 5.7),
               (12.8, 5.3), (12.8, 7.2), (10.0, 7.2), (9.8, 5.7), (5.5, 5.7)])


def office():
    """Four rooms of 4 by 4.4 m on each side of a corridor 2.4 m wide, each
    with its door in the same place and a desk; only cupboards tell them apart."""
    boxes = []
    for k in range(4):
        x = 4.0 * k
        boxes += [(x + 3.9, 0, x + 4.0, 4.8, WALL), (x + 3.9, 7.2, x + 4.0, 12, WALL)]
        for y in (4.7, 7.2):
            boxes += [(x, y, x + 1.4, y + 0.1, WALL), (x + 2.5, y, x + 4.0, y + 0.1, WALL)]
        boxes += [(x + 0.3, 0.4, x + 1.9, 1.2, 0.75), (x + 0.3, 10.8, x + 1.9, 11.6, 0.75)]
    boxes += [(3.0, 0.1, 3.9, 0.6, 1.9), (11.4, 2.0, 11.9, 3.2, 1.9), (4.1, 11.4, 4.6, 11.9, 1.9), (15.2, 8.6, 15.9, 9.4, 1.2)]
    boxes += [(16, 4.7, 18.1, 4.8, WALL), (16, 7.2, 18.1, 7.3, WALL), (18.1, 0, 18.2, 4.8, WALL), (18.1, 7.2, 18.2, 12, WALL),
              (21.0, 1.5, 22.6, 2.3, 0.9 + 0.75), (18.2, 9.5, 18.7, 11.5, 0.9 + 1.9)]
    return World(
        size=(24.0, 12.0), loft=0.9, up=[(18.1, 0, 24, 12)], flight=(16.0, 4.8, 18.1, 7.2, "+x", 6), boxes=boxes,
        people=[((21.5, 6.6), (2.0, 6.6), 0.9, 0.35), ((9.95, 2.6), (9.95, 9.6), 0.8, 0.2),
                ((22.8, 3.2), (19.6, 9.0), 0.8, 0.5), ((5.9, 3.6), (5.9, 6.2), 0.6, 0.7)],
        start=(1.1, 6.0, 0.0), goal=(22.0, 9.6),
        route=[(5.9, 6.0), (5.9, 2.6), (5.9, 6.0), (9.9, 6.0), (9.9, 9.4), (9.9, 6.0), (13.9, 6.0), (13.9, 3.0), (13.9, 6.0),
               (20.0, 6.0), (22.4, 4.0), (22.4, 9.0), (20.0, 9.6), (20.0, 6.0), (13.0, 6.0), (2.0, 6.0)])


def hall():
    """Pillars in two even rows, stalls along one side, a stage with its steps up along y."""
    boxes = [(x, y, x + 0.5, y + 0.5, WALL) for x in (6.0, 13.0, 20.0) for y in (5.0, 10.0)]
    boxes += [(3.0, 0.1, 5.4, 1.1, 1.0), (9.0, 0.1, 10.6, 1.1, 2.2), (16.5, 0.1, 19.5, 1.1, 1.0), (27.0, 3.0, 27.9, 5.0, 2.2),
              (0.1, 9.0, 1.0, 11.0, 1.3)]
    return World(
        size=(28.0, 18.0), loft=0.6, up=[(10, 14.5, 22, 18)], flight=(14.0, 13.0, 16.0, 14.5, "+y", 3),
        boxes=boxes,
        people=[((3.0, 3.0), (24.0, 3.4), 1.0, 0.4), ((15.2, 16.0), (15.2, 7.5), 0.7, 0.2), ((25.0, 12.0), (9.0, 8.0), 0.9, 0.6),
                ((4.0, 14.0), (8.5, 3.0), 0.9, 0.1), ((20.5, 16.6), (11.5, 16.6), 0.7, 0.5), ((17.5, 2.0), (17.5, 12.0), 0.8, 0.8)],
        start=(2.0, 2.5, 0.0), goal=(20.0, 16.5),
        route=[(11.5, 2.5), (24.5, 2.5), (25.0, 8.0), (16.5, 7.8), (4.0, 7.8), (4.0, 13.5), (9.0, 12.5), (15.0, 12.0), (15.0, 15.8),
               (20.5, 16.2), (11.5, 16.2), (15.0, 15.8), (15.0, 12.0), (9.5, 11.6), (9.5, 7.8), (4.0, 7.0), (2.5, 3.0)])


def house():
    """Six metres of small rooms, up four steps to the last ones, towards the start's side."""
    boxes = [(4.4, 0, 4.5, 1.2, WALL), (4.4, 2.1, 4.5, 4.4, WALL), (0, 4.4, 2.0, 4.5, WALL), (2.9, 4.4, 8.0, 4.5, WALL),
             (8.9, 4.4, 10.5, 4.5, WALL), (5.7, 4.5, 5.8, 5.6, WALL), (5.7, 7.0, 5.8, 9, WALL), (2.9, 4.5, 3.0, 6.4, WALL), (2.9, 7.3, 3.0, 9, WALL),
             (0.3, 3.3, 1.5, 4.3, 0.45), (3.5, 3.0, 4.4, 4.4, 0.85), (6.4, 0.1, 8.4, 0.9, 0.45), (9.8, 2.0, 10.4, 3.6, 1.8),
             (9.6, 8.0, 10.4, 8.9, 0.75), (0.3, 7.6, 1.9, 8.9, 0.7 + 0.5), (3.8, 8.3, 5.0, 8.9, 0.7 + 1.8)]
    return World(
        size=(10.5, 9.0), loft=0.7, up=[(0, 4.5, 5.8, 9.0)], flight=(5.8, 5.6, 7.5, 7.0, "-x", 4),
        boxes=boxes + [(2.0, 4.4, 2.9, 4.5, WALL)],
        people=[((9.0, 1.4), (5.2, 3.6), 0.6, 0.2), ((8.4, 7.4), (8.4, 3.0), 0.7, 0.6), ((4.3, 7.8), (4.3, 5.2), 0.5, 0.4)],
        start=(1.0, 1.6, 0.0), goal=(1.2, 5.6),
        route=[(5.6, 1.65), (8.4, 2.0), (8.45, 5.4), (8.4, 6.3), (4.6, 6.3), (4.0, 6.85), (1.6, 6.85), (1.2, 5.6), (1.6, 6.85),
               (4.0, 6.85), (4.6, 6.3), (8.4, 6.3), (8.45, 5.4), (8.4, 2.0), (5.6, 1.65), (2.0, 1.6)])


def way(stands, size, start, goal, step=0.1):
    """The cells of a shortest way over places where it can stand; none, if there is none."""
    nx, ny = round(size[0] / step), round(size[1] / step)
    cell = lambda p: (int(p[0] / step), int(p[1] / step))  # noqa: E731
    at = lambda c: ((c[0] + 0.5) * step, (c[1] + 0.5) * step)  # noqa: E731
    a, b = cell(start), cell(goal)
    came, todo = {a: None}, deque([a])
    while todo:
        c = todo.popleft()
        if c == b:
            back = []
            while c:
                back.append(at(c))
                c = came[c]
            return back[::-1]
        for d in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            n = (c[0] + d[0], c[1] + d[1])
            if n not in came and 0 <= n[0] < nx and 0 <= n[1] < ny and stands(*at(n)):
                came[n] = c
                todo.append(n)
    return []


def kept_off(people, box):
    """The people, turning back 0.4 m before the hole `box` if it is on their way."""
    out = []
    for a, b, v, s in people:
        us = [k / 200 for k in range(201)]
        over = [u for u in us if all(lo - 0.4 < p + u * (q - p) < hi + 0.4 for p, q, lo, hi in zip(a, b, box[:2], box[2:4]))]
        if over:
            at = lambda u: tuple(p + u * (q - p) for p, q in zip(a, b))  # noqa: E731
            lo, hi = (0.0, over[0]) if over[0] > 1 - over[-1] else (over[-1], 1.0)
            if hi - lo < 0.02:
                continue
            a, b = at(lo), at(hi)
        out.append((a, b, v, s))
    return out


def hole(world, top, stands, k, shut):
    """For start k: a hole (x0, y0, x1, y1, how deep) in a level floor, on a
    short way to the goal, 2.5 m or more from the start and 1.5 from the goal,
    0.5 m or more from the stairs, 0.6 to 1.6 m a side, 0.3 to 2 m deep. With `shut` there is no way round
    it (it goes from wall to wall if it must), else there is, 0.9 m wide or wider."""
    rng = np.random.default_rng(9000 + k)
    path = way(stands, world.size, world.start, world.goal)
    path = [p for p in path if math.dist(p, world.start[:2]) > 2.5 and math.dist(p, world.goal) > 1.5]
    x0, y0, x1, y1 = world.flight[:4]
    path = [p for p in path if not (x0 - 0.9 < p[0] < x1 + 0.9 and y0 - 0.9 < p[1] < y1 + 0.9)]
    for _ in range(2000):
        x, y = path[rng.integers(len(path))]
        w, h, deep = rng.uniform((0.6, 0.6, 0.3), (1.6, 1.6, 2.0))
        x, y = x + rng.uniform(-0.3, 0.3), y + rng.uniform(-0.3, 0.3)
        a, b, c, d = (round(v / CELL) for v in (x - w / 2, y - h / 2, x + w / 2, y + h / 2))
        z = world.ground(x, y)
        clear = lambda a, b, c, d: a >= 1 and b >= 1 and c < top.shape[1] and d < top.shape[0] and np.allclose(top[b:d, a:c], z)  # noqa: E731
        if not clear(a, b, c, d):
            continue
        if shut:  # on, sideways, to the walls
            i, j = (a + c) // 2, (b + d) // 2
            spans = []
            for di, dj in ((1, 0), (0, 1)):
                lo = hi = 0
                while np.isclose(top[j - (lo + 1) * dj, i - (lo + 1) * di], z):
                    lo += 1
                while np.isclose(top[j + (hi + 1) * dj, i + (hi + 1) * di], z):
                    hi += 1
                spans.append((lo + hi, lo, hi))
            if spans[0] < spans[1]:
                a, c = i - spans[0][1], i + spans[0][2] + 1
            else:
                b, d = j - spans[1][1], j + spans[1][2] + 1
            if not clear(a, b, c, d):
                continue
        box = (a * CELL, b * CELL, c * CELL, d * CELL)
        if box[0] < x1 + 0.5 and box[2] > x0 - 0.5 and box[1] < y1 + 0.5 and box[3] > y0 - 0.5:
            continue
        if math.dist(world.start[:2], (min(max(world.start[0], box[0]), box[2]), min(max(world.start[1], box[1]), box[3]))) < 2.2:
            continue
        off = lambda x, y, r: math.hypot(max(box[0] - x, 0, x - box[2]), max(box[1] - y, 0, y - box[3])) > r  # noqa: E731
        if shut:
            ok = not way(lambda x, y: stands(x, y) and off(x, y, 0.2), world.size, world.start, world.goal)
        else:
            ok = way(lambda x, y: stands(x, y) and off(x, y, 0.6), world.size, world.start, world.goal)
        if ok:
            return (*(round(v, 1) for v in box), round(float(deep), 2))
    raise SystemExit(f"no hole for start {k}")


WORLDS = {w.__name__: w for w in (room, office, hall, house)}
