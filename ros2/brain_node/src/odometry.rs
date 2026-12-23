//! Where the robot has gone, from its wheels' speed and its gyro's turn rate:
//! wheels turned on the spot slip, a gyro does not mind. What
//! `robot_localization`'s EKF gives with those two inputs, in the node.

use crate::{wrap, Pose};

/// Longer than this between readings, and what it did meanwhile is unknown (s).
const GAP_S: f64 = 0.5;

#[derive(Default)]
pub struct Odometry {
    pose: Pose,
    /// The last reading's time and turn rate.
    last: Option<(f64, f64)>,
    /// When the others were last told.
    told: f64,
}

impl Odometry {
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
