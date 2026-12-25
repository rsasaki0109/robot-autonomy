//! The command to follow a plan with, chosen by playing commands forward as
//! the robot speeds up and turns (the node's `foresee`). The same sums as
//! `scripts/ros2/foresee.py`.

use crate::follow::{at, Point};
use crate::{wrap, Pose};
use std::f64::consts::{FRAC_PI_2, PI};

const STEP_S: f64 = 0.1;
/// Steps played forward (1.6 s), and those with the first turn (0.4 s).
const STEPS: usize = 16;
const FIRST: usize = 4;
/// What counts, against the squared distance to the plan (m² s): being near
/// a person, within a body's width of a wall, and just outside that.
const PERSON: f64 = 40.0;
const WALL: f64 = 20.0;
const NEAR_WALL: f64 = 0.2;
/// From the robot's rim to a person's centre (m): as bad as it gets, and
/// where it stops counting, which grows with how far ahead one looks (m/s).
const TOUCH_M: f64 = 0.08;
const KEEP_M: f64 = 0.33;
const SPREAD_MPS: f64 = 0.1;
const WALL_M: f64 = 0.05;
/// Standing with nothing better to do than stand: turn on the spot to the
/// first place of the plan's next second (s) this far off (m), when more than
/// this off it (rad). Not to where it is a second later: a plan round a pillar
/// starts to the side, and facing past the corner it would stand for good.
const FACE_S: f64 = 1.0;
const FACE_M: f64 = 0.15;
const FACE_RAD: f64 = 0.15;
/// Nobody is near: no person within this (m).
const ALONE_M: f64 = 1.5;

/// A map's wall cells: their indices (row by row) in order.
#[derive(Clone, Debug)]
pub struct Walls {
    pub cells: Vec<u32>,
    pub width: usize,
    pub resolution: f64,
    pub origin: [f64; 2],
}

/// How far the nearest wall cell is, for the cells around a place.
struct Gaps<'a> {
    walls: &'a Walls,
    i0: i64,
    j0: i64,
    side: i64,
    gap: Vec<f64>,
}

impl Walls {
    /// The distances (m, at most `most`) from the cells within `reach` of
    /// (x, y) to the nearest wall cell.
    fn around(&self, x: f64, y: f64, reach: f64, most: f64) -> Gaps<'_> {
        let cells = |m: f64| (m / self.resolution).ceil() as i64;
        let (n, k) = (cells(reach) + 1, cells(most));
        let mut out = Gaps {
            walls: self,
            i0: self.cell(x, 0) - n,
            j0: self.cell(y, 1) - n,
            side: 2 * n + 1,
            gap: Vec::new(),
        };
        out.gap = vec![most; (out.side * out.side) as usize];
        let width = self.width as i64;
        for row in (out.j0 - k).max(0)..out.j0 + out.side + k {
            let columns = [out.i0 - k, out.i0 + out.side + k].map(|i| i.clamp(0, width));
            let [from, to] = columns.map(|i| {
                let index = row * width + i;
                self.cells.partition_point(|c| i64::from(*c) < index)
            });
            for c in &self.cells[from..to] {
                let (i, j) = (i64::from(*c) - row * width - out.i0, row - out.j0);
                for v in (j - k).max(0)..=(j + k).min(out.side - 1) {
                    for u in (i - k).max(0)..=(i + k).min(out.side - 1) {
                        let d2 = (v - j) * (v - j) + (u - i) * (u - i);
                        let g = &mut out.gap[(v * out.side + u) as usize];
                        *g = g.min((d2 as f64).sqrt() * self.resolution);
                    }
                }
            }
        }
        out
    }

    fn cell(&self, p: f64, axis: usize) -> i64 {
        ((p - self.origin[axis]) / self.resolution).floor() as i64
    }
}

impl Gaps<'_> {
    fn at(&self, x: f64, y: f64) -> f64 {
        let u = (self.walls.cell(x, 0) - self.i0).clamp(0, self.side - 1);
        let v = (self.walls.cell(y, 1) - self.j0).clamp(0, self.side - 1);
        self.gap[(v * self.side + u) as usize]
    }
}

/// The robot: its speeds (m/s; `slowest` below 0 if it may back up), turn
/// (rad/s), how fast it changes them, and its radius (m).
#[derive(Clone, Copy, Debug)]
pub struct Robot {
    pub slowest: f64,
    pub fastest: f64,
    pub turn: f64,
    pub accel: f64,
    pub turn_accel: f64,
    pub radius: f64,
}

/// People as [x, y, vx, vy], and when they were seen there (s).
#[derive(Clone, Debug, Default)]
pub struct People {
    pub seen: f64,
    pub at: Vec<[f64; 4]>,
}

impl People {
    /// Whether somebody is near: whom it stands still for, or is held by.
    pub fn near(&self, x: f64, y: f64) -> bool {
        self.at.iter().any(|p| (p[0] - x).hypot(p[1] - y) < ALONE_M)
    }
}

/// (speed, turn) for now: of 9 speeds, 9 turns and 5 turns to go on with
/// after 0.4 s, the one whose motion over 1.6 s stays nearest where the plan
/// is, off people (walking on as they were) and off walls. `moving`: the
/// speed and turn rate now. Where none of them does better than standing (the
/// way on starts to the side, and a wall is ahead), it turns to the plan first.
pub fn foresee(
    [x, y, yaw]: Pose,
    moving: [f64; 2],
    plan: &[Point],
    t: f64,
    people: &People,
    walls: &Walls,
    robot: &Robot,
) -> [f64; 2] {
    let (lo, hi, most) = (robot.slowest, robot.fastest, robot.turn);
    let speed = |k: usize| lo + (hi - lo) * k as f64 / 8.0;
    let turn = |k: usize| -most + 2.0 * most * k as f64 / 8.0;
    let (dv, dw) = (robot.accel * STEP_S, robot.turn_accel * STEP_S);
    let fastest = moving[0].abs().max(lo.abs()).max(hi.abs());
    let widest = robot.radius + WALL_M + walls.resolution;
    let gaps = walls.around(x, y, fastest * STEPS as f64 * STEP_S, widest);
    let ahead: [f64; STEPS] = std::array::from_fn(|k| (k + 1) as f64 * STEP_S);
    let on_plan = ahead.map(|a| at(plan, t + a));
    // Infinite once it is `most_cost` or more, as it only grows.
    let cost_of = |c: f64, w1: f64, w2: f64, most_cost: f64| {
        let ([mut v, mut w], mut cost) = (moving, 0.0);
        let (mut x, mut y, mut yaw) = (x, y, yaw);
        for (k, (ahead, [px, py])) in ahead.iter().zip(on_plan).enumerate() {
            let want = if k < FIRST { w1 } else { w2 };
            v += (c - v).clamp(-dv, dv);
            w += (want - w).clamp(-dw, dw);
            yaw += w * STEP_S;
            x += v * yaw.cos() * STEP_S;
            y += v * yaw.sin() * STEP_S;
            cost += ((x - px) * (x - px) + (y - py) * (y - py)) * STEP_S;
            for [qx, qy, ux, uy] in &people.at {
                let gone = t + ahead - people.seen;
                let (dx, dy) = (x - (qx + ux * gone), y - (qy + uy * gone));
                let d = (dx * dx + dy * dy).sqrt() - (robot.radius + TOUCH_M);
                let reach = KEEP_M - TOUCH_M + SPREAD_MPS * ahead;
                let near = (1.0 - d.max(0.0) / reach).max(0.0);
                cost += PERSON * near * near * STEP_S;
            }
            let off = gaps.at(x, y) - 0.5 * walls.resolution - robot.radius;
            if off < 0.0 {
                cost += WALL * STEP_S;
            }
            cost += NEAR_WALL * (WALL_M - off).max(0.0);
            if cost >= most_cost {
                return f64::INFINITY;
            }
        }
        cost + 0.002 * w1.abs() + 0.002 * (c - moving[0]).abs()
    };
    let (mut best, mut command) = (f64::INFINITY, [0.0; 2]);
    for (c, w1) in (0..81).map(|k| (speed(k / 9), turn(k % 9))) {
        for w2 in (0..9).step_by(2).map(turn) {
            // Not for a difference that is only rounding.
            let most_cost = best - 1e-9;
            let cost = cost_of(c, w1, w2, most_cost);
            if cost < most_cost {
                (best, command) = (cost, [c, w1]);
            }
        }
    }
    if command == [0.0; 2] && moving[0].abs() < 0.05 && !people.near(x, y) {
        let next = (1..=(FACE_S / STEP_S).round() as usize)
            .map(|k| at(plan, t + k as f64 * STEP_S))
            .find(|[px, py]| (px - x).hypot(py - y) > FACE_M);
        if let Some([px, py]) = next {
            let mut off = wrap((py - y).atan2(px - x) - yaw);
            if lo < 0.0 && off.abs() > FRAC_PI_2 {
                off = wrap(off + PI); // backwards, then
            }
            if off.abs() > FACE_RAD {
                command[1] = (2.0 * off).clamp(-most, most);
            }
        }
    }
    command
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROBOT: Robot = Robot {
        slowest: -0.5,
        fastest: 0.5,
        turn: 1.9,
        accel: 1.0,
        turn_accel: 2.0,
        radius: 0.22,
    };

    fn walls(cells: Vec<u32>) -> Walls {
        Walls {
            cells,
            width: 100,
            resolution: 0.05,
            origin: [-2.5, -2.5],
        }
    }

    /// Along +x at 0.5 m/s from the origin.
    fn plan() -> Vec<Point> {
        (0..40)
            .map(|k| [f64::from(k) * 0.1, f64::from(k) * 0.05, 0.0])
            .collect()
    }

    #[test]
    fn it_drives_on_with_nobody_there() {
        let [v, w] = foresee(
            [0.0; 3],
            [0.5, 0.0],
            &plan(),
            0.0,
            &People::default(),
            &walls(vec![]),
            &ROBOT,
        );
        assert!(v > 0.4 && w.abs() < 1e-9, "{v} {w}");
    }

    #[test]
    fn it_does_not_drive_into_someone_coming() {
        let people = People {
            seen: 0.0,
            at: vec![[1.3, 0.0, -0.8, 0.0]],
        };
        let on = foresee(
            [0.0; 3],
            [0.5, 0.0],
            &plan(),
            0.0,
            &people,
            &walls(vec![]),
            &ROBOT,
        );
        assert!(on[0] < 0.4 || on[1].abs() > 0.4, "{on:?}");
    }

    #[test]
    fn it_turns_to_a_plan_that_starts_to_the_side_of_a_wall_ahead() {
        // The wall's cells 0.35 m ahead, across; the plan goes along it.
        let ahead = walls((40..60).map(|j| j * 100 + 57).collect());
        let plan: Vec<Point> = (0..40)
            .map(|k| f64::from(k) * 0.1)
            .map(|t| [t, 0.0, -0.46 * t])
            .collect();
        let nobody = People::default();
        let [v, w] = foresee([0.0; 3], [0.0; 2], &plan, 0.0, &nobody, &ahead, &ROBOT);
        assert!(w.abs() > 0.4, "{v} {w}");
    }

    #[test]
    fn it_turns_to_where_a_plan_round_a_pillar_starts() {
        // As it stood for ten minutes in the corridor world: a wall to its
        // left, a pillar behind that sticks out of it, the plan down and then
        // back past them.
        let wall = (49..51).flat_map(|j| (24..77).map(move |i| j * 100 + i));
        let pillar = [4826, 4827, 4829, 4830, 4831, 4726, 4727, 4728, 4729, 4730];
        let mut cells: Vec<u32> = pillar.into_iter().chain(wall).collect();
        cells.sort_unstable();
        let around = walls(cells);
        let mut places = vec![[-0.85, -0.45], [-0.85, -0.5]];
        places.extend((0..9).map(|k| [-0.85 - 0.05 * f64::from(k), -0.55]));
        places.extend([[-1.29, -0.51], [-1.32, -0.48], [-1.36, -0.45]]);
        places.extend((0..7).map(|k| [-1.36 - 0.05 * f64::from(k), -0.45]));
        let timed = places
            .iter()
            .zip(0..)
            .map(|(p, k)| [f64::from(k) * 0.1, p[0], p[1]]);
        let plan: Vec<Point> = timed.collect();
        let nobody = People::default();
        let (mut pose, mut moving) = ([-0.834, -0.333, 0.26], [0.0; 2]);
        for k in 0..100 {
            // The plan is made anew every 0.4 s.
            let t = f64::from(k % 8) * 0.05;
            let [v, w] = foresee(pose, moving, &plan, t, &nobody, &around, &ROBOT);
            moving[0] += (v - moving[0]).clamp(-0.05, 0.05);
            moving[1] += (w - moving[1]).clamp(-0.1, 0.1);
            pose[2] += moving[1] * 0.05;
            pose[0] += moving[0] * pose[2].cos() * 0.05;
            pose[1] += moving[0] * pose[2].sin() * 0.05;
        }
        assert!(pose[1] < -0.4, "still at {pose:?}");
    }

    #[test]
    fn the_nearest_wall_cell() {
        // Row 50, columns 60 and 99; row 51, column 0 (not next to row 50's 99).
        let w = walls(vec![5060, 5099, 5100]);
        let g = w.around(0.01, 0.01, 0.8, 0.3);
        assert!((g.at(0.51, 0.01) - 0.0).abs() < 1e-9);
        assert!((g.at(0.41, 0.01) - 0.1).abs() < 1e-9);
        assert!((g.at(0.01, 0.01) - 0.3).abs() < 1e-9);
    }
}
