//! Find the robot again on the map when its localisation has slipped.
//!
//! A shove the wheels do not feel (someone walking into the robot) moves it
//! without the odometry knowing; AMCL can lose it then, and with it the map:
//! walls are no longer where the laser sees them. [`Relocaliser`] scores a
//! scan against the map (the share of its returns within 8 cm of a wall)
//! and, when that share is low, searches the poses round the current one for
//! the one that fits best (`scripts/ros2/relocalise.py`, in Rust).

use crate::Pose;

pub(crate) const TOL_M: f64 = 0.08;
/// Distances are kept in millimetres, in a byte.
const FAR_MM: u8 = u8::MAX;

pub struct Relocaliser {
    res: f64,
    origin: [f64; 2],
    width: usize,
    height: usize,
    /// How far (mm) each cell is from the nearest wall, up to `FAR_MM`.
    dist: Vec<u8>,
}

impl Relocaliser {
    /// `walls`: the wall cells (row by row from `origin`).
    pub fn new(
        walls: impl IntoIterator<Item = usize>,
        (width, height): (usize, usize),
        res: f64,
        origin: [f64; 2],
    ) -> Self {
        let mm = |m: f64| (m * 1000.0).round().min(f64::from(FAR_MM)) as u8;
        let (step, diag) = (mm(res), mm(res * std::f64::consts::SQRT_2));
        let mut dist = vec![FAR_MM; width * height];
        for k in walls {
            dist[k] = 0;
        }
        // Chamfer: down the map with the neighbours above and before, then
        // up it with those below and after.
        let mut relax = |j: usize, i: usize, before: bool| {
            let k = j * width + i;
            let mut d = dist[k];
            let mut near = |on: bool, at: usize, far: u8| {
                if on {
                    d = d.min(dist[at].saturating_add(far));
                }
            };
            if before {
                near(i > 0, k.wrapping_sub(1), step);
                near(j > 0, k.wrapping_sub(width), step);
                near(j > 0 && i > 0, k.wrapping_sub(width + 1), diag);
                near(j > 0 && i + 1 < width, (k + 1).wrapping_sub(width), diag);
            } else {
                near(i + 1 < width, k + 1, step);
                near(j + 1 < height, k + width, step);
                near(j + 1 < height && i + 1 < width, k + width + 1, diag);
                near(j + 1 < height && i > 0, k + width - 1, diag);
            }
            dist[k] = d;
        };
        for j in 0..height {
            for i in 0..width {
                relax(j, i, true);
            }
        }
        for j in (0..height).rev() {
            for i in (0..width).rev() {
                relax(j, i, false);
            }
        }
        Self {
            res,
            origin,
            width,
            height,
            dist,
        }
    }

    pub(crate) fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    pub(crate) fn resolution(&self) -> f64 {
        self.res
    }

    pub(crate) fn origin(&self) -> [f64; 2] {
        self.origin
    }

    /// Each cell's distance to a wall, up to `FAR_MM`.
    pub(crate) fn millimetres(&self) -> &[u8] {
        &self.dist
    }

    /// The cell at (x, y), None off the map.
    pub(crate) fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let i = (x - self.origin[0]) / self.res;
        let j = (y - self.origin[1]) / self.res;
        let on = i >= 0.0 && j >= 0.0 && i < self.width as f64 && j < self.height as f64;
        on.then(|| j as usize * self.width + i as usize)
    }

    pub(crate) fn distance(&self, x: f64, y: f64) -> f64 {
        // On the map neither is negative, and `as` below rounds them down.
        let i = (x - self.origin[0]) / self.res;
        let j = (y - self.origin[1]) / self.res;
        if i < 0.0 || j < 0.0 || i >= self.width as f64 || j >= self.height as f64 {
            return f64::from(FAR_MM) / 1000.0;
        }
        f64::from(self.dist[j as usize * self.width + i as usize]) / 1000.0
    }

    /// The share of the points (in the robot's frame) on a wall, at `pose`.
    pub fn fit(&self, points: &[[f64; 2]], pose: Pose) -> f64 {
        let on = placed(points, pose).filter(|p| self.distance(p[0], p[1]) < TOL_M);
        on.count() as f64 / points.len() as f64
    }

    /// The mean distance to a wall, each at most twice `TOL_M`.
    pub(crate) fn cost(&self, points: &[[f64; 2]], by: [f64; 2]) -> f64 {
        self.cost_within(points, by, |_| true)
            .unwrap_or(f64::INFINITY)
    }

    /// [`Self::cost`], or None once what it comes to at least is not `worth`
    /// going on for: asked every 16 points, as the cost only grows.
    pub(crate) fn cost_within(
        &self,
        points: &[[f64; 2]],
        by: [f64; 2],
        worth: impl Fn(f64) -> bool,
    ) -> Option<f64> {
        let n = points.len() as f64;
        let mut sum = 0.0;
        for some in points.chunks(16) {
            for p in some {
                sum += self.distance(p[0] + by[0], p[1] + by[1]).min(2.0 * TOL_M);
            }
            if !worth(sum / n) {
                return None;
            }
        }
        Some(sum / n)
    }

    /// The pose near `pose` the points fit best, and its fit: coarse then fine.
    pub fn search(
        &self,
        points: &[[f64; 2]],
        pose: Pose,
        window_m: f64,
        window_rad: f64,
    ) -> (Pose, f64) {
        let mut best = (f64::INFINITY, pose);
        for (step_m, step_rad, wm, wr) in [
            (0.05, 0.035, window_m, window_rad),
            (0.01, 0.007, 0.05, 0.035),
        ] {
            let [cx, cy, cyaw] = best.1;
            let offs = steps(-wm, wm, step_m);
            for yaw in steps(cyaw - wr, cyaw + wr, step_rad) {
                let base: Vec<_> = placed(points, [cx, cy, yaw]).collect();
                for &dx in &offs {
                    for &dy in &offs {
                        let cost = self.cost(&base, [dx, dy]);
                        if cost < best.0 {
                            best = (cost, [cx + dx, cy + dy, yaw]);
                        }
                    }
                }
            }
        }
        (best.1, self.fit(points, best.1))
    }

    /// [`Self::search`] for when the heading may be anywhere (wheels spinning
    /// while someone holds the robot turn the odometry's heading round):
    /// every heading at 5 deg, positions within a metre at 0.1 m, on some 60
    /// of the points; the best 4 then refined.
    pub fn search_wide(&self, points: &[[f64; 2]], pose: Pose) -> (Pose, f64) {
        const KEEP: usize = 4;
        let some: Vec<_> = points
            .iter()
            .step_by((points.len() / 60).max(1))
            .copied()
            .collect();
        let offs = steps(-1.0, 1.0, 0.1);
        let mut scored = Vec::new();
        for k in 0..72 {
            let yaw = f64::from(k) * 5f64.to_radians();
            let base: Vec<_> = placed(&some, [pose[0], pose[1], yaw]).collect();
            let mut here = Vec::with_capacity(offs.len() * offs.len());
            for &dx in &offs {
                for &dy in &offs {
                    here.push((
                        self.cost(&base, [dx, dy]),
                        [pose[0] + dx, pose[1] + dy, yaw],
                    ));
                }
            }
            here.sort_by(|a, b| a.0.total_cmp(&b.0));
            scored.extend(here.into_iter().take(KEEP));
        }
        scored.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut best = (pose, 0.0);
        for (_, start) in scored.into_iter().take(KEEP) {
            let found = self.search(points, start, 0.1, 0.1);
            if found.1 > best.1 {
                best = found;
            }
        }
        best
    }
}

pub(crate) fn placed(points: &[[f64; 2]], pose: Pose) -> impl Iterator<Item = [f64; 2]> + '_ {
    let (s, c) = pose[2].sin_cos();
    points
        .iter()
        .map(move |p| [c * p[0] - s * p[1] + pose[0], s * p[0] + c * p[1] + pose[1]])
}

/// From `lo` to `hi` (with it, if a step falls there).
pub(crate) fn steps(lo: f64, hi: f64, step: f64) -> Vec<f64> {
    let n = ((hi + 1e-9 - lo) / step).ceil() as usize;
    (0..n).map(|k| lo + k as f64 * step).collect()
}

/// A scan's returns (up to 180, evenly) in the robot's frame, the laser at
/// `laser` in it.
pub fn scan_points(
    ranges: &[f32],
    angle_min: f64,
    increment: f64,
    laser: Pose,
    range_max: f64,
) -> Vec<[f64; 2]> {
    let pts: Vec<_> = ranges
        .iter()
        .enumerate()
        .map(|(i, r)| (laser[2] + angle_min + i as f64 * increment, f64::from(*r)))
        .filter(|(_, r)| r.is_finite() && 0.05 < *r && *r < range_max)
        .map(|(a, r)| [laser[0] + r * a.cos(), laser[1] + r * a.sin()])
        .collect();
    let every = pts.len().div_ceil(180).max(1);
    pts.into_iter().step_by(every).collect()
}
