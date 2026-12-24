"""The command to follow a plan with, chosen by playing commands forward as
the robot speeds up and turns (`brain_node.py`'s `foresee`). The same sums
as `ros2/brain_node/src/foresee.rs`; `brain_node_check.py` holds the two
together.
"""

import numpy as np

HORIZON_S, STEP_S, FIRST_S = 1.6, 0.1, 0.4
# What counts, against the squared distance to the plan (m² s): being near a
# person, within a body's width of a wall, and just outside that.
PERSON, WALL, NEAR_WALL = 40.0, 20.0, 0.2
# From the robot's rim to a person's centre (m): as bad as it gets, and where
# it stops counting, which grows with how far ahead one looks (m/s).
TOUCH_M, KEEP_M, SPREAD_MPS = 0.08, 0.33, 0.1
WALL_M = 0.05
# Standing with nothing better to do than stand: turn on the spot to the first
# place of the plan's next second (s) this far off (m), when more than this off
# it (rad). Not to where it is a second later: a plan round a pillar starts to
# the side, and facing past the corner it would stand for good.
# Not with a person nearer than ALONE_M (m): someone it stands still for.
FACE_S, FACE_M, FACE_RAD, ALONE_M = 1.0, 0.15, 0.15, 1.5


class Walls:
    """The map's wall cells, and how far the nearest is around a place."""

    def __init__(self, cells, resolution, origin):
        """`cells`: (row, column) of each."""
        self.cells, self.res, self.origin = np.asarray(cells, dtype=int).reshape(-1, 2), resolution, origin

    def around(self, x, y, reach, most):
        """gap(X, Y): the distance (m, at most `most`) from the cell a place is
        in to the nearest wall cell, for places within `reach` of (x, y)."""
        n, k = int(np.ceil(reach / self.res)) + 1, int(np.ceil(most / self.res))
        i0 = int(np.floor((x - self.origin[0]) / self.res)) - n
        j0 = int(np.floor((y - self.origin[1]) / self.res)) - n
        side = 2 * n + 1
        near = self.cells - [j0, i0]
        near = near[((near >= -k) & (near < side + k)).all(1)]
        jj, ii = np.mgrid[:side, :side]
        gap = np.full((side, side), most)
        for j, i in near:
            gap = np.minimum(gap, np.sqrt((jj - j) ** 2 + (ii - i) ** 2) * self.res)

        def at(px, py):
            i = np.clip(np.floor((px - self.origin[0]) / self.res).astype(int) - i0, 0, side - 1)
            j = np.clip(np.floor((py - self.origin[1]) / self.res).astype(int) - j0, 0, side - 1)
            return gap[j, i]

        return at


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def plan_at(plan, t):
    if t <= plan[0][0]:
        return plan[0][1], plan[0][2]
    for a, b in zip(plan, plan[1:]):
        if t <= b[0]:
            u = (t - a[0]) / max(b[0] - a[0], 1e-9)
            return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])
    return plan[-1][1], plan[-1][2]


def foresee(pose, moving, plan, t, people, walls, robot):
    """(speed, turn) for now: of 9 speeds, 9 turns and 5 turns to go on with
    after 0.4 s, the one whose motion over 1.6 s stays nearest where the plan
    is, off people (`people`: [x, y, vx, vy] as seen at `robot["seen"]`,
    walking on as they were) and off walls. `moving`: the speed and turn rate
    now; `robot`: slowest, fastest, turn, accel, turn_accel, radius.
    Where none of them does better than standing (the way on starts to the
    side, and a wall is ahead), it turns to the plan first."""
    x, y, yaw = pose
    lo, hi, most = robot["slowest"], robot["fastest"], robot["turn"]
    speeds = [lo + (hi - lo) * k / 8 for k in range(9)]
    turns = [-most + 2 * most * k / 8 for k in range(9)]
    c, w1, w2 = (np.array(a) for a in zip(*((s, a, b) for s in speeds for a in turns for b in turns[::2])))
    X, Y, H = np.full(c.shape, x), np.full(c.shape, y), np.full(c.shape, yaw)
    v, w, cost = np.full(c.shape, moving[0]), np.full(c.shape, moving[1]), np.zeros(c.shape)
    dv, dw, radius = robot["accel"] * STEP_S, robot["turn_accel"] * STEP_S, robot["radius"]
    fastest = max(abs(moving[0]), abs(lo), abs(hi))
    gap = walls.around(x, y, fastest * HORIZON_S, radius + WALL_M + walls.res)
    for k in range(round(HORIZON_S / STEP_S)):
        want = w1 if k < round(FIRST_S / STEP_S) else w2
        v = v + np.clip(c - v, -dv, dv)
        w = w + np.clip(want - w, -dw, dw)
        H = H + w * STEP_S
        X, Y = X + v * np.cos(H) * STEP_S, Y + v * np.sin(H) * STEP_S
        ahead = (k + 1) * STEP_S
        px, py = plan_at(plan, t + ahead)
        cost += ((X - px) * (X - px) + (Y - py) * (Y - py)) * STEP_S
        for qx, qy, ux, uy in people:
            gone = t + ahead - robot["seen"]
            dx, dy = X - (qx + ux * gone), Y - (qy + uy * gone)
            d = np.sqrt(dx * dx + dy * dy) - (radius + TOUCH_M)
            near = np.maximum(0.0, 1.0 - np.maximum(d, 0.0) / (KEEP_M - TOUCH_M + SPREAD_MPS * ahead))
            cost += PERSON * near * near * STEP_S
        off = gap(X, Y) - 0.5 * walls.res - radius
        cost += WALL * (off < 0.0) * STEP_S + NEAR_WALL * np.maximum(0.0, WALL_M - off)
    cost += 0.002 * np.abs(w1) + 0.002 * np.abs(c - moving[0])
    # The first of those within rounding of the best, so as not to hang on it.
    k = int(np.flatnonzero(cost <= cost.min() + 1e-9)[0])
    v, w = float(c[k]), float(w1[k])
    alone = all(np.hypot(p[0] - x, p[1] - y) >= ALONE_M for p in people)
    if v == 0.0 and w == 0.0 and abs(moving[0]) < 0.05 and alone:
        for k in range(1, round(FACE_S / STEP_S) + 1):
            px, py = plan_at(plan, t + k * STEP_S)
            if np.hypot(px - x, py - y) > FACE_M:
                off = wrap(np.arctan2(py - y, px - x) - yaw)
                if lo < 0.0 and abs(off) > np.pi / 2:
                    off = wrap(off + np.pi)  # backwards, then
                if abs(off) > FACE_RAD:
                    w = float(np.clip(2.0 * off, -most, most))
                break
    return v, w
