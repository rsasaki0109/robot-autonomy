//! The velocity that follows a plan, and the check that it keeps a
//! footprint off the walls.

use crate::{wrap, Pose};
use std::f64::consts::{FRAC_PI_2, PI};

/// A point of a plan: time (s), x, y (m).
pub type Point = [f64; 3];
/// A velocity in the robot's frame: ahead, left (m/s), turn (rad/s).
pub type Velocity = [f64; 3];

/// How the robot follows (`brain_node`'s parameters of these names).
#[derive(Clone, Debug)]
pub struct Follow {
    pub kp: f64,
    pub holonomic: bool,
    pub max_speed: f64,
    pub max_turn: f64,
    pub goal_tolerance: f64,
    pub yaw_goal_tolerance: f64,
    pub pre_turn: bool,
    pub lookahead_s: f64,
    pub tight_follow: bool,
    pub reverse: bool,
}

/// What there is to follow.
#[derive(Clone, Copy, Debug)]
pub struct Task<'a> {
    pub plan: &'a [Point],
    /// With a footprint: the plan's heading at each point.
    pub facing: &'a [f64],
    pub goal: [f64; 2],
    pub goal_yaw: Option<f64>,
    /// Whether the robot has a footprint (not a circle).
    pub footprint: bool,
}

/// Where the plan is at `t`.
pub fn at(plan: &[Point], t: f64) -> [f64; 2] {
    let first = plan[0];
    if t <= first[0] {
        return [first[1], first[2]];
    }
    for w in plan.windows(2) {
        let (a, b) = (w[0], w[1]);
        if t <= b[0] {
            let u = (t - a[0]) / (b[0] - a[0]).max(1e-9);
            return [a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])];
        }
    }
    let last = plan[plan.len() - 1];
    [last[1], last[2]]
}

/// For `tight_follow`: the point `ahead_m` along the plan's path past where
/// it passes nearest (x, y), but no further than `ahead_m` past where the
/// plan is at `t` (so the robot still waits where the plan waits), how far
/// the path goes on from there (m), and the index of the plan point that
/// ends the carrot's segment.
pub fn on_path(plan: &[Point], t: f64, x: f64, y: f64, ahead_m: f64) -> ([f64; 2], f64, usize) {
    let mut s_at = vec![0.0];
    for w in plan.windows(2) {
        s_at.push(s_at[s_at.len() - 1] + (w[1][1] - w[0][1]).hypot(w[1][2] - w[0][2]));
    }
    let end = s_at[s_at.len() - 1];
    let (mut near, mut s_near, mut s_time) = (f64::INFINITY, 0.0, 0.0);
    let [tx, ty] = at(plan, t);
    for (k, w) in plan.windows(2).enumerate() {
        let (ax, ay) = (w[0][1], w[0][2]);
        let (dx, dy) = (w[1][1] - ax, w[1][2] - ay);
        let l2 = dx * dx + dy * dy;
        if l2 < 1e-12 {
            continue;
        }
        let nearest = |qx: f64, qy: f64| {
            let u = (((qx - ax) * dx + (qy - ay) * dy) / l2).clamp(0.0, 1.0);
            let d = (ax + u * dx - qx).hypot(ay + u * dy - qy);
            (d, s_at[k] + u * l2.sqrt())
        };
        let (d, s) = nearest(x, y);
        if d < near {
            (near, s_near) = (d, s);
        }
        let (d, s) = nearest(tx, ty);
        if d < 1e-6 {
            s_time = s;
        }
    }
    let want = (s_near + ahead_m)
        .min(f64::max(s_time, s_near) + ahead_m)
        .min(end);
    for k in 0..plan.len() - 1 {
        if s_at[k + 1] >= want && s_at[k + 1] > s_at[k] {
            let u = (want - s_at[k]) / (s_at[k + 1] - s_at[k]);
            let (a, b) = (plan[k], plan[k + 1]);
            return (
                [a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])],
                end - s_near,
                k + 1,
            );
        }
    }
    let last = plan[plan.len() - 1];
    ([last[1], last[2]], end - s_near, plan.len() - 1)
}

/// The direction to the first point of the plan, from `t` on, more than
/// 0.3 m from (x, y); None if it stays within that.
pub fn heading_ahead(plan: &[Point], t: f64, x: f64, y: f64) -> Option<f64> {
    let p = plan
        .iter()
        .find(|p| p[0] >= t && (p[1] - x).hypot(p[2] - y) > 0.3)?;
    Some((p[2] - y).atan2(p[1] - x))
}

/// How far it is along the plan from `now`, then on to the goal (m); and how
/// long to the plan's end if it ends at the goal, else at full speed (s).
pub fn remaining(
    plan: &[Point],
    goal: [f64; 2],
    pose: Pose,
    now: f64,
    max_speed: f64,
) -> (f64, f64) {
    let speed = max_speed.max(1e-6);
    let mut pts = plan.iter().filter(|p| p[0] >= now).peekable();
    if pts.peek().is_none() {
        let d = (goal[0] - pose[0]).hypot(goal[1] - pose[1]);
        return (d, d / speed);
    }
    let (mut d, mut last) = (0.0, [pose[0], pose[1]]);
    for p in pts {
        d += (p[1] - last[0]).hypot(p[2] - last[1]);
        last = [p[1], p[2]];
    }
    let rest = (goal[0] - last[0]).hypot(goal[1] - last[1]);
    (
        d + rest,
        (plan[plan.len() - 1][0] - now).max(0.0) + rest / speed,
    )
}

impl Follow {
    fn turn(&self, err: f64) -> f64 {
        (2.0 * err).clamp(-self.max_turn, self.max_turn)
    }

    /// Whether to go backward: where the way is behind, switching at 100 and
    /// 80 degrees so as not to dither.
    fn back_up(err: f64, backing: bool) -> bool {
        err.abs() > if backing { 80f64 } else { 100f64 }.to_radians()
    }

    /// The velocity at `t` from `pose`, no faster than `cap`. `backing`:
    /// whether the robot is going backward, kept from one call to the next.
    pub fn velocity(
        &self,
        task: &Task,
        pose: Pose,
        t: f64,
        cap: Option<f64>,
        backing: &mut bool,
    ) -> Velocity {
        let [x, y, yaw] = pose;
        if (task.goal[0] - x).hypot(task.goal[1] - y) <= self.goal_tolerance {
            // Arrived: turn in place to the goal's heading, if it has one.
            let err = task.goal_yaw.map_or(0.0, |g| wrap(g - yaw));
            let off = err.abs() > self.yaw_goal_tolerance * 0.5;
            return [0.0, 0.0, if off { self.turn(err) } else { 0.0 }];
        }
        let plan = task.plan;
        if plan.is_empty() {
            return [0.0; 3];
        }
        let ([px, py], [nx, ny]) = (at(plan, t), at(plan, t + 0.2));
        let mut vx = (nx - px) / 0.2 + self.kp * (px - x);
        let mut vy = (ny - py) / 0.2 + self.kp * (py - y);
        let mut speed = vx.hypot(vy);
        let vmax = cap.map_or(self.max_speed, |c| c.min(self.max_speed));
        if speed > vmax {
            (vx, vy, speed) = (vx / speed * vmax, vy / speed * vmax, vmax);
        }
        if speed <= 0.05 {
            if !self.pre_turn || self.holonomic {
                return [0.0; 3];
            }
            // Waiting: face where the plan goes next, so as to set off, or
            // dodge, without turning first.
            let Some(ahead) = heading_ahead(plan, t, x, y) else {
                return [0.0; 3];
            };
            let mut err = wrap(ahead - yaw);
            if self.reverse && err.abs() > FRAC_PI_2 {
                err = wrap(err - PI); // set off backward
            }
            return [0.0, 0.0, self.turn(err)];
        }
        if self.holonomic {
            let (s, c) = yaw.sin_cos();
            let turn = self.turn(wrap(vy.atan2(vx) - yaw));
            return [c * vx + s * vy, -s * vx + c * vy, turn];
        }
        if self.tight_follow && task.footprint {
            return self.tight(task, pose, t, speed, backing);
        }
        let mut err = wrap(vy.atan2(vx) - yaw);
        if self.lookahead_s > 0.0 {
            // Steer for where the plan will be a little ahead, to start each
            // turn before the plan does.
            let [lx, ly] = at(plan, t + self.lookahead_s);
            if (lx - x).hypot(ly - y) > 0.1 {
                err = wrap((ly - y).atan2(lx - x) - yaw);
            }
        }
        if self.reverse {
            *backing = Self::back_up(err, *backing);
            if *backing {
                err = wrap(err - PI);
            }
        }
        let sign = if self.reverse && *backing { -1.0 } else { 1.0 };
        [sign * speed * err.cos().max(0.0), 0.0, self.turn(err)]
    }

    /// Along the path, not the clock: turn on the spot where the heading is
    /// off by more than 20 degrees (as the planner checked the outline
    /// turning), else drive at the carrot.
    fn tight(
        &self,
        task: &Task,
        [x, y, yaw]: Pose,
        t: f64,
        speed: f64,
        backing: &mut bool,
    ) -> Velocity {
        let ([cx, cy], left, k) = on_path(task.plan, t, x, y, 0.2);
        let faces = task.facing.len() == task.plan.len();
        let small = 20f64.to_radians();
        let far = (cx - x).hypot(cy - y);
        if left < 0.2 && far < 0.15 && faces {
            // Near the end: hold the goal's heading (the plan's, if none; the
            // plan ends only where it can turn to it) and close the gap along
            // the body, rather than turn to point at a goal a few centimetres
            // to one side, or to face a replanned move of a few centimetres.
            let err = wrap(task.goal_yaw.unwrap_or(task.facing[k]) - yaw);
            let mut on = yaw.cos() * (cx - x) + yaw.sin() * (cy - y);
            if !self.reverse {
                on = on.max(0.0);
            }
            let go = (2.0 * on).clamp(-0.1, 0.1) * err.cos();
            return [
                if err.abs() < small { go } else { 0.0 },
                0.0,
                self.turn(err),
            ];
        }
        if far <= 0.03 {
            return [0.0; 3];
        }
        let way = (cy - y).atan2(cx - x);
        let mut err = wrap(way - yaw);
        if self.reverse {
            // Forward or back as the plan has it (it checked the outline
            // facing that way).
            *backing = if faces {
                wrap(task.facing[k] - way).abs() > FRAC_PI_2
            } else {
                Self::back_up(err, *backing)
            };
            if *backing {
                err = wrap(err - PI);
            }
        }
        let mut go = 0.0;
        if err.abs() < small {
            go = speed.min(left.max(0.0) / 0.5 + 0.05) * err.cos();
            if self.reverse && *backing {
                go = -go;
            }
        }
        [go, 0.0, self.turn(err)]
    }
}

/// A footprint with each point moved `padding` outward along x and y, as
/// Nav2's `padFootprint`.
pub fn padded(outline: &[[f64; 2]], padding: f64) -> Vec<[f64; 2]> {
    let pad = |v: f64| if v == 0.0 { v } else { v + padding.copysign(v) };
    outline.iter().map(|p| p.map(pad)).collect()
}

/// The map's walls, and the outline to keep off them.
pub struct Guard<'a> {
    pub outline: &'a [[f64; 2]],
    /// The wall cells' centres, and the cell size (m).
    pub walls: &'a [[f64; 2]],
    pub res: f64,
    pub margin_m: f64,
    pub horizon_s: f64,
}

/// What [`Guard::check`] did to a velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Guarded {
    Kept,
    Halved,
    TurnOnly,
    Escaped,
}

impl Guard<'_> {
    /// The least distance (m) from the outline at any of `poses` to a wall
    /// cell's box (its centre, less half a cell); 0 or less where it covers
    /// one.
    pub fn gap(&self, poses: &[Pose]) -> f64 {
        let n = self.outline.len();
        let edges: Vec<_> = (0..n)
            .map(|k| (self.outline[k], self.outline[(k + 1) % n]))
            .collect();
        let reach = self
            .outline
            .iter()
            .map(|p| p[0].hypot(p[1]))
            .fold(0.0, f64::max)
            + 0.5;
        let mut gap = f64::INFINITY;
        for &[x, y, yaw] in poses {
            let (s, c) = yaw.sin_cos();
            for w in self.walls {
                let (dx, dy) = (w[0] - x, w[1] - y);
                if dx.abs() + dy.abs() >= reach * 1.5 {
                    continue;
                }
                let (px, py) = (c * dx + s * dy, -s * dx + c * dy);
                let (mut dist, mut inside) = (f64::INFINITY, false);
                for (a, b) in &edges {
                    let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
                    let u = (((px - a[0]) * ex + (py - a[1]) * ey) / (ex * ex + ey * ey))
                        .clamp(0.0, 1.0);
                    dist = dist.min((px - a[0] - u * ex).hypot(py - a[1] - u * ey));
                    if (a[1] > py) != (b[1] > py) && px < ex * (py - a[1]) / (ey + 1e-12) + a[0] {
                        inside = !inside;
                    }
                }
                gap = gap.min(if inside { -dist } else { dist } - self.res / 2.0);
            }
        }
        gap
    }

    fn ahead(&self, pose: Pose, v: Velocity) -> f64 {
        self.gap(&rollout(pose, v, self.horizon_s))
    }

    /// The velocity, unless played forward it brings the outline nearer a
    /// wall than the margin (or, inside that, nearer than it is now): then
    /// at half the speed or turning only, the first that does not; else, of
    /// small moves and turns on the spot, the one that takes the outline
    /// furthest from the walls, if that is further than now; else standing.
    pub fn check(&self, pose: Pose, v: Velocity) -> (Velocity, Guarded) {
        let now = self.gap(&[pose]);
        let need = now.min(self.margin_m) - 0.002;
        for (v, what) in [
            (v, Guarded::Kept),
            ([v[0] * 0.5, v[1] * 0.5, v[2]], Guarded::Halved),
            ([0.0, 0.0, v[2]], Guarded::TurnOnly),
        ] {
            if self.ahead(pose, v) >= need {
                return (v, what);
            }
        }
        let mut best = (f64::NEG_INFINITY, [0.0; 3]);
        for go in [-0.1, 0.0, 0.1] {
            for turn in [-0.5, 0.0, 0.5] {
                if go != 0.0 || turn != 0.0 {
                    let gap = self.ahead(pose, [go, 0.0, turn]);
                    if gap >= best.0 {
                        best = (gap, [go, 0.0, turn]);
                    }
                }
            }
        }
        let v = if best.0 > now + 0.002 {
            best.1
        } else {
            [0.0; 3]
        };
        (v, Guarded::Escaped)
    }
}

/// The poses a velocity reaches every 0.1 s over `horizon_s` from `pose`.
pub fn rollout([mut x, mut y, mut yaw]: Pose, [vx, vy, wz]: Velocity, horizon_s: f64) -> Vec<Pose> {
    const STEP_S: f64 = 0.1;
    let n = (horizon_s / STEP_S).round_ties_even().max(1.0) as usize;
    (0..n)
        .map(|_| {
            let (s, c) = yaw.sin_cos();
            x += (c * vx - s * vy) * STEP_S;
            y += (s * vx + c * vy) * STEP_S;
            yaw += wz * STEP_S;
            [x, y, yaw]
        })
        .collect()
}
