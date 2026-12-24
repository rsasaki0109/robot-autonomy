//! Where the robot has gone, from its wheels' speed and its gyro's turn rate:
//! wheels turned on the spot slip, a gyro does not mind. What
//! `robot_localization`'s EKF gives with those two inputs, in the node.

use crate::tf::{rotate, times, unit, yaw_of};
use crate::{wrap, Pose};

/// Longer than this between readings, and what it did meanwhile is unknown (s).
const GAP_S: f64 = 0.5;

/// Leaning over by more than this, the robot has been tipped over (its cosine:
/// 25 degrees).
const TIPPED: f64 = 0.906;
/// The accelerometer rights the gyro's lean at this rate (1/s) while it feels
/// nothing much but gravity (m/s²).
const RIGHTING: f64 = 0.5;
const GRAVITY: f64 = 9.81;
const STILL: f64 = 1.0;

/// How the robot lies, from the gyro's three turn rates. Rolled over by
/// someone and set up again, it faces another way, which the turn rate about
/// its own upright axis alone does not tell.
pub struct Attitude {
    /// Robot to world.
    q: [f64; 4],
    last: Option<(f64, [f64; 3])>,
}

impl Default for Attitude {
    fn default() -> Self {
        Self {
            q: [0.0, 0.0, 0.0, 1.0],
            last: None,
        }
    }
}

impl Attitude {
    /// The gyro read `rate` (rad/s) and the accelerometer `felt` (m/s²) at
    /// `t`, both along the robot's axes.
    pub fn turned(&mut self, t: f64, rate: [f64; 3], felt: [f64; 3]) {
        if rate.iter().any(|v| !v.is_finite()) {
            return;
        }
        let (then, was) = self.last.unwrap_or((t, rate));
        let dt = t - then;
        if dt < 0.0 && dt > -GAP_S {
            return; // out of order
        }
        self.last = Some((t, rate));
        if dt <= 0.0 || dt > GAP_S {
            return;
        }
        let half = |v: [f64; 3]| unit([0.5 * v[0], 0.5 * v[1], 0.5 * v[2], 1.0]);
        let turn = std::array::from_fn(|k| 0.5 * (was[k] + rate[k]) * dt);
        self.q = unit(times(self.q, half(turn)));
        let size = felt.iter().map(|v| v * v).sum::<f64>().sqrt();
        if (size - GRAVITY).abs() < STILL {
            let [x, y, _] = rotate(self.q, felt.map(|v| v / size));
            let u = RIGHTING * dt;
            self.q = times(half([y * u, -x * u, 0.0]), self.q);
        }
    }

    pub fn yaw(&self) -> f64 {
        yaw_of(self.q)
    }

    pub fn tipped(&self) -> bool {
        rotate(self.q, [0.0, 0.0, 1.0])[2] < TIPPED
    }
}

#[derive(Default)]
pub struct Odometry {
    pose: Pose,
    /// The last reading's time and turn rate.
    last: Option<(f64, f64)>,
    /// When the others were last told.
    told: f64,
}

impl Odometry {
    /// As `turned`, the robot facing `yaw`.
    pub fn faced(
        &mut self,
        t: f64,
        yaw: f64,
        speed: (f64, f64),
        every: f64,
    ) -> Option<(Pose, bool)> {
        let dt = self.last.map_or(0.0, |l| t - l.0);
        let rate = if dt > 0.0 && dt <= GAP_S {
            wrap(yaw - self.pose[2]) / dt
        } else {
            0.0
        };
        self.last = self.last.map(|l| (l.0, rate));
        self.turned(t, rate, speed, every)
    }

    /// The gyro read `rate` rad/s at `t`, the wheels (`ahead`, `left`) m/s:
    /// the pose since the start, and whether to tell others: `every` s have
    /// gone by since they were last told.
    pub fn turned(
        &mut self,
        t: f64,
        rate: f64,
        (ahead, left): (f64, f64),
        every: f64,
    ) -> Option<(Pose, bool)> {
        if !rate.is_finite() {
            return None;
        }
        let (then, was) = self.last.unwrap_or((t, rate));
        let dt = t - then;
        if dt < 0.0 && dt > -GAP_S {
            return None; // out of order
        }
        self.last = Some((t, rate));
        if dt <= GAP_S && dt > 0.0 {
            let turn = 0.5 * (was + rate) * dt;
            let (s, c) = (self.pose[2] + 0.5 * turn).sin_cos();
            self.pose[0] += (ahead * c - left * s) * dt;
            self.pose[1] += (ahead * s + left * c) * dt;
            self.pose[2] = wrap(self.pose[2] + turn);
        }
        let due = t - self.told >= every - 1e-6 || t < self.told;
        if due {
            self.told = t;
        }
        Some((self.pose, due))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rolled_over_and_set_up_again_it_knows_where_it_faces() {
        // Onto its side (roll), round by 90 degrees about the world's upright
        // (its own y axis then), and back up.
        let (mut a, mut t) = (Attitude::default(), 0.0);
        let mut turn = |a: &mut Attitude, rate: [f64; 3]| {
            for _ in 0..200 {
                t += 0.005;
                a.turned(t, rate, [0.0; 3]);
            }
        };
        let quarter = std::f64::consts::FRAC_PI_2;
        turn(&mut a, [0.0; 3]);
        turn(&mut a, [quarter, 0.0, 0.0]);
        assert!(a.tipped());
        turn(&mut a, [0.0, quarter, 0.0]);
        turn(&mut a, [-quarter, 0.0, 0.0]);
        assert!(!a.tipped());
        assert!((a.yaw() - quarter).abs() < 0.03, "{}", a.yaw());
    }

    #[test]
    fn gravity_rights_it() {
        let mut a = Attitude::default();
        a.turned(0.0, [0.8, 0.0, 0.0], [0.0; 3]);
        a.turned(0.5, [0.8, 0.0, 0.0], [0.0; 3]);
        for k in 0..2000 {
            a.turned(0.5 + 0.005 * f64::from(k), [0.0; 3], [0.0, 0.0, 9.8]);
        }
        assert!(rotate(a.q, [0.0, 0.0, 1.0])[2] > 0.9999);
    }

    #[test]
    fn a_circle_comes_back_to_its_start() {
        let mut o = Odometry::default();
        let (mut told, mut far) = (0, 0.0_f64);
        for k in 0..=2000 {
            let t = 10.0 + f64::from(k) * 0.005;
            if let Some((p, due)) = o.turned(t, std::f64::consts::TAU / 10.0, (0.5, 0.0), 0.03) {
                told += i32::from(due);
                far = far.max(p[0].hypot(p[1]));
            }
        }
        let [x, y, yaw] = o.pose;
        assert!(x.hypot(y) < 1e-6 && yaw.abs() < 1e-9, "{:?}", o.pose);
        assert!((far - 10.0 * 0.5 / std::f64::consts::PI).abs() < 1e-3);
        assert_eq!(told, 334);
    }

    #[test]
    fn a_gap_or_a_late_reading_moves_nothing() {
        let mut o = Odometry::default();
        for t in [1.0, 1.1, 5.0, 4.9] {
            o.turned(t, 1.0, (1.0, 0.0), 0.0);
        }
        assert!((o.pose[2] - 0.1).abs() < 1e-9);
        assert!((o.pose[0] - 0.1).abs() < 1e-3);
    }
}
