"""The buildings `stairs_nav2.py` runs in: STAIRS_WORLD=room (the demo's room
with a loft), office (a corridor of rooms much alike, up six steps to more),
hall (28 by 18 m: its walls out of the lidar's sight from the middle; a stage)
or house (small rooms, doors of 0.9 m, up four steps the other way)."""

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


WORLDS = {w.__name__: w for w in (room, office, hall, house)}
