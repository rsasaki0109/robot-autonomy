//! Where the robot is on the map, from every scan (`localise:=true`, in
//! AMCL's place).
//!
//! AMCL looks at the scan once the wheels have turned 0.25 m, and believes
//! them within some 20 %: pushed by someone, a robot is moved without its
//! wheels saying so, and AMCL loses it. [`Tracker`] fits each scan to the map
//! near where the odometry carries the last fit, within [`REACH_M`]: further
//! than a person walks it from one scan to the next. The heading comes from
//! the gyro, which feels a push; the fit only trims it, and not at all while
//! the scan fits badly. When it has fitted badly for a while (the robot was
//! tipped over, or stood among a crowd) the search widens, to where someone
//! could have pushed it since and near the gyro's heading: a symmetric room
//! looks the same turned half round.

use crate::relocalise::{placed, steps, Relocaliser, TOL_M};
use crate::{compose, inverse, Pose};

/// How far off the odometry's word a fit may be, a scan (m, rad).
const REACH_M: f64 = 0.2;
const REACH_RAD: f64 = 0.1;
/// What being a metre (a radian) off the odometry's word costs against the
/// scan's mean distance to the walls (m): what keeps the place along a
/// corridor, where the scan fits anywhere.
const PULL_M: f64 = 0.3;
const PULL_RAD: f64 = 0.09;
/// The share of the scan on a wall when it fits, when its place (but not its
/// heading) is still to be believed, and to believe a place found far off.
const FITS: f64 = 0.7;
const HALF_FITS: f64 = 0.5;
const SURE: f64 = 0.85;
/// Fitting badly for this long (s), look further: as far as a walking person
/// pushes (m/s), at most (m), and this far round (rad).
const LOST_S: f64 = 0.6;
const PUSHED_MPS: f64 = 0.8;
const FAR_M: f64 = 3.0;
const FAR_RAD: f64 = 0.35;
/// The same once it has been tipped over, which the gyro's turn rate about
/// the robot's own upright misses some of; short of half round.
const TIPPED_RAD: f64 = 1.05;
/// The scans' word on the speed is smoothed over this long (s), and counts
/// against the wheels' when this far off it (m/s).
const SLIP_S: f64 = 0.4;
const SLIP_MPS: f64 = 0.15;
/// Fewer returns than this say nothing.
const FEWEST: usize = 20;

pub struct Tracker {
    /// Where the odometry's frame is on the map.
    odom_at: Pose,
    /// How long the scan has fitted badly (s), and when the last one was.
    lost_s: f64,
    last_t: Option<f64>,
    scans: u32,
    /// Tipped over since the scan last fitted.
    tipped: bool,
    /// How much faster forward the robot goes than its wheels (m/s).
    faster: f64,
}

impl Tracker {
    /// The robot is at `pose` on the map and at `odom` in the odometry's
    /// frame. A pose given by hand is out by some: the first scan that does
    /// not fit there is looked for around it.
    pub fn new(pose: Pose, odom: Pose) -> Self {
        Self {
            odom_at: compose(pose, inverse(odom)),
            lost_s: LOST_S,
            last_t: None,
            scans: 0,
            tipped: false,
            faster: 0.0,
        }
    }

    /// Where the odometry's frame is on the map.
    pub fn odom_at(&self) -> Pose {
        self.odom_at
    }

    /// How much faster forward the robot goes than its wheels say (m/s; pushed,
    /// or held by a wall they spin against), 0 for what is only noise.
    pub fn faster(&self) -> f64 {
        if self.faster.abs() > SLIP_MPS {
            self.faster
        } else {
            0.0
        }
    }

    /// How long the scan has not fitted the map (s).
    pub fn lost_s(&self) -> f64 {
        self.lost_s
    }

    /// Takes the scan of time `t`: `points` in the robot's frame, the robot
    /// at `odom` in the odometry's; with `upright` false (tipped over) the
    /// laser sees the floor, and only the time counts. Returns where the
    /// robot is on the map.
    pub fn scan(
        &mut self,
        map: &Relocaliser,
        points: &[[f64; 2]],
        odom: Pose,
        t: f64,
        upright: bool,
    ) -> Pose {
        let dt = self.last_t.map_or(0.0, |l| (t - l).clamp(0.0, 1.0));
        self.last_t = Some(t);
        self.scans = self.scans.wrapping_add(1);
        let told = compose(self.odom_at, odom);
        self.tipped |= !upright;
        let usable = upright && points.len() >= FEWEST;
        let (near, share) = if usable {
            // Still pushed, or held, as over the last scans.
            let on = self.faster() * dt;
            let (s, c) = told[2].sin_cos();
            let guess = [told[0] + on * c, told[1] + on * s, told[2]];
            let found = fitted(map, points, guess, (REACH_M, REACH_RAD), (PULL_M, PULL_RAD));
            (found, map.fit(points, found))
        } else {
            (told, 0.0)
        };
        if dt > 0.0 && share >= HALF_FITS {
            let (dx, dy) = (near[0] - told[0], near[1] - told[1]);
            let more = (dx * told[2].cos() + dy * told[2].sin()) / dt;
            self.faster += (1.0 - (-dt / SLIP_S).exp()) * (more - self.faster);
        }
        let here = if share >= FITS {
            (self.lost_s, self.tipped) = (0.0, false);
            near
        } else {
            self.lost_s += dt;
            let far = (usable && self.lost_s >= LOST_S && self.scans.is_multiple_of(2))
                .then(|| far_off(map, points, told, (self.lost_s, self.tipped)))
                .filter(|p| map.fit(points, *p) >= SURE);
            match far {
                Some(found) => {
                    (self.lost_s, self.tipped) = (0.0, false);
                    found
                }
                None if share >= HALF_FITS => [near[0], near[1], told[2]],
                None => told,
            }
        };
        self.odom_at = compose(here, inverse(odom));
        here
    }
}

/// The pose within `reach` (m, rad) of `told` that the points fit best, coarse
/// then fine, each metre and radian off it costing `pull`.
pub(crate) fn fitted(
    map: &Relocaliser,
    points: &[[f64; 2]],
    told: Pose,
    (reach_m, reach_rad): (f64, f64),
    (pull_m, pull_rad): (f64, f64),
) -> Pose {
    let mut best = (f64::INFINITY, told);
    // The first place looked for is `told` itself among others: nothing worse
    // can win, and most places are given up after a few points.
    let base: Vec<_> = placed(points, told).collect();
    let bound = map.cost(&base, [0.0; 2]);
    for (step_m, step_rad, wm, wr) in [
        (0.05, 0.035, reach_m, reach_rad),
        (0.01, 0.0117, 0.04, 0.0235),
    ] {
        let [cx, cy, cyaw] = best.1;
        let offs = around(wm, step_m);
        for turn in around(wr, step_rad) {
            let yaw = cyaw + turn;
            let base: Vec<_> = placed(points, [cx, cy, yaw]).collect();
            let off = pull_rad * (yaw - told[2]).powi(2);
            for &dx in &offs {
                for &dy in &offs {
                    let (x, y) = (cx + dx, cy + dy);
                    let far = (x - told[0]).powi(2) + (y - told[1]).powi(2);
                    let whole = |cost: f64| cost + pull_m * far + off;
                    let worth = |cost| whole(cost) < best.0 && whole(cost) <= bound;
                    if let Some(cost) = map.cost_within(&base, [dx, dy], worth) {
                        best = (whole(cost), [x, y, yaw]);
                    }
                }
            }
        }
    }
    best.1
}

/// The best fit as far from `told` as the robot may have been pushed in
/// `lost_s`: every 0.1 m and 4 degrees on half the points, the best four of
/// those then refined.
fn far_off(
    map: &Relocaliser,
    points: &[[f64; 2]],
    told: Pose,
    (lost_s, tipped): (f64, bool),
) -> Pose {
    const KEEP: usize = 4;
    let half: Vec<_> = points.iter().step_by(2).copied().collect();
    let offs = around((0.3 + PUSHED_MPS * lost_s).min(FAR_M), 0.1);
    let mut best: Vec<(f64, Pose)> = Vec::with_capacity(KEEP + 1);
    let round = if tipped { TIPPED_RAD } else { FAR_RAD };
    for turn in around(round, 0.07) {
        let yaw = told[2] + turn;
        let base: Vec<_> = placed(&half, [told[0], told[1], yaw]).collect();
        for &dx in &offs {
            for &dy in &offs {
                let cost = map.cost(&base, [dx, dy]);
                if best.len() < KEEP || cost < best[KEEP - 1].0 {
                    let k = best.partition_point(|b| b.0 <= cost);
                    best.insert(k, (cost, [told[0] + dx, told[1] + dy, yaw]));
                    best.truncate(KEEP);
                }
            }
        }
    }
    let refined = best
        .iter()
        .map(|b| fitted(map, points, b.1, (0.1, 0.07), (0.0, 0.0)));
    refined
        .map(|p| (map.fit(points, p), p))
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map_or(told, |b| b.1)
}

/// From `-reach` to `reach` by `step`, through 0.
fn around(reach: f64, step: f64) -> Vec<f64> {
    let n = (reach / step).round();
    steps(-n * step, n * step, step)
}

/// How far off the place may be (m), a standard deviation to tell others.
pub fn sigma(lost_s: f64) -> f64 {
    0.25 * TOL_M + PUSHED_MPS * lost_s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wrap;

    /// A 6 m x 4 m room with a pillar off its middle, at 5 cm.
    fn room() -> Relocaliser {
        let (w, h) = (140, 100);
        let wall = |i: usize, j: usize| {
            let edge = (i == 10 || i == 130) && (10..=90).contains(&j)
                || (j == 10 || j == 90) && (10..=130).contains(&i);
            edge || (90..98).contains(&i) && (30..38).contains(&j)
        };
        let cells = (0..w * h).filter(|k| wall(k % w, k / w));
        Relocaliser::new(cells, (w, h), 0.05, [0.0, 0.0])
    }

    /// What a laser on the robot at `at` sees, every 4 degrees, 5 cm a step.
    fn seen(map: &Relocaliser, at: Pose) -> Vec<[f64; 2]> {
        let ray = |k: usize| {
            let a = k as f64 * 4f64.to_radians();
            let (s, c) = (at[2] + a).sin_cos();
            let hit = steps(0.1, 8.0, 0.01)
                .into_iter()
                .find(|r| map.cost(&[[at[0] + r * c, at[1] + r * s]], [0.0; 2]) < 0.02)?;
            Some([hit * a.cos(), hit * a.sin()])
        };
        (0..90).filter_map(ray).collect()
    }

    fn off(a: Pose, b: Pose) -> (f64, f64) {
        ((a[0] - b[0]).hypot(a[1] - b[1]), wrap(a[2] - b[2]).abs())
    }

    #[test]
    fn a_push_the_wheels_do_not_feel_is_followed() {
        let map = room();
        let mut real = [2.0, 2.0, 0.3];
        let odom = [0.0, 0.0, 0.0]; // the wheels stand all along
        let mut t = Tracker::new(real, odom);
        for k in 0..12 {
            real[0] += 0.16; // 0.8 m/s, five scans a second
            let here = t.scan(&map, &seen(&map, real), odom, f64::from(k) * 0.2, true);
            let (m, rad) = off(here, real);
            assert!(m < 0.06 && rad < 0.05, "{k}: {here:?} at {real:?}");
        }
    }

    #[test]
    fn wheels_that_spin_against_a_wall_are_not_believed() {
        let map = room();
        let real = [2.0, 2.0, 0.0];
        let mut t = Tracker::new(real, [0.0; 3]);
        for k in 0..15 {
            let odom = [0.092 * f64::from(k), 0.0, 0.0]; // 0.46 m/s
            let here = t.scan(&map, &seen(&map, real), odom, f64::from(k) * 0.2, true);
            assert!(off(here, real).0 < 0.06, "{k}: {here:?}");
        }
        assert!((t.faster() + 0.46).abs() < 0.08, "{}", t.faster());
    }

    #[test]
    fn blind_for_a_while_it_finds_itself_again() {
        let map = room();
        let start = [2.0, 1.5, 1.0];
        let mut t = Tracker::new(start, [0.0; 3]);
        t.scan(&map, &seen(&map, start), [0.0; 3], 0.0, true);
        // Tipped over for two seconds, and set down a metre off.
        for k in 1..=10 {
            let here = t.scan(&map, &[], [0.0; 3], f64::from(k) * 0.2, false);
            assert!(off(here, start).0 < 0.05);
        }
        let real = [2.7, 2.2, 1.1];
        let mut here = start;
        for k in 11..14 {
            here = t.scan(&map, &seen(&map, real), [0.0; 3], f64::from(k) * 0.2, true);
        }
        let (m, rad) = off(here, real);
        assert!(m < 0.06 && rad < 0.05, "{here:?}");
        assert!(t.lost_s() == 0.0);
    }

    #[test]
    fn a_scan_of_something_else_moves_nothing() {
        let map = room();
        let start = [2.0, 1.5, 0.0];
        let mut t = Tracker::new(start, [0.0; 3]);
        t.scan(&map, &seen(&map, start), [0.0; 3], 0.0, true);
        let crowd: Vec<_> = (0..60)
            .map(|k| f64::from(k) * 0.1)
            .map(|a| [0.6 * a.cos(), 0.6 * a.sin()])
            .collect();
        for k in 1..20 {
            let here = t.scan(&map, &crowd, [0.0; 3], f64::from(k) * 0.2, true);
            assert!(off(here, start).0 < 0.05, "{k}: {here:?}");
        }
        assert!(t.lost_s() > 3.0);
    }
}
