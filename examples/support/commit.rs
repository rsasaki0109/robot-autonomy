//! Keeping to the last plan when a new one turns back (`nav_brain
//! --commit`): a differential drive that is told to cross in front of a
//! person, then to back out, then to cross again, stands in the person's
//! way while it stops and turns each time. A new plan that sets off the
//! other way from the last one is taken only if the last one has got
//! riskier than it, or the robot has left the last one.

use glam::DVec3;

/// A new plan "turns back" when it sets off over this far (rad) from where
/// the last one goes.
const TURN_BACK_RAD: f64 = std::f64::consts::FRAC_PI_2;
/// How far ahead (s) a plan's way is taken.
const AHEAD_S: f64 = 1.0;
/// The robot is still on the last plan within this (m).
const ON_M: f64 = 0.3;

/// Where `plan` ([t, x, y]) is at `t`, between its points.
fn at(plan: &[[f64; 3]], t: f64) -> Option<DVec3> {
    let k = plan.iter().position(|p| p[0] >= t)?;
    if k == 0 {
        return Some(DVec3::new(plan[0][1], plan[0][2], 0.0));
    }
    let (a, b) = (plan[k - 1], plan[k]);
    let f = ((t - a[0]) / (b[0] - a[0]).max(1e-9)).clamp(0.0, 1.0);
    Some(DVec3::new(
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
        0.0,
    ))
}

/// Which way `plan` goes from `t` over the next [`AHEAD_S`], if it moves.
fn way(plan: &[[f64; 3]], t: f64) -> Option<DVec3> {
    let d = at(plan, t + AHEAD_S)? - at(plan, t)?;
    (d.length() > 0.05).then_some(d)
}

/// The rest of `old` (the last plan sent) from `t`, to follow instead of
/// `new`, if `new` turns back from it while `old` is still no riskier
/// (`risk`: its highest collision probability on the latest forecast)
/// than `new`, or under `threshold`, and the robot (`here`) is still on it.
pub(crate) fn keep(
    old: &[[f64; 3]],
    new: &[[f64; 3]],
    t: f64,
    here: DVec3,
    risk: impl Fn(&[[f64; 3]]) -> f64,
    threshold: f64,
) -> Option<Vec<[f64; 3]>> {
    let rest: Vec<[f64; 3]> = old.iter().copied().filter(|p| p[0] >= t).collect();
    if rest.len() < 10 {
        return None; // under a second of it left
    }
    let on = at(old, t)?;
    if (on - DVec3::new(here.x, here.y, 0.0)).length() > ON_M {
        return None;
    }
    let (a, b) = (way(old, t)?, way(new, t)?);
    if a.angle_between(b) <= TURN_BACK_RAD {
        return None;
    }
    (risk(&rest) <= risk(new).max(threshold)).then_some(rest)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(t0: f64, from: [f64; 2], v: [f64; 2]) -> Vec<[f64; 3]> {
        (0..=30)
            .map(|k| {
                let s = 0.1 * f64::from(k);
                [t0 + s, from[0] + v[0] * s, from[1] + v[1] * s]
            })
            .collect()
    }

    #[test]
    fn a_plan_that_turns_back_waits_for_the_last_to_get_riskier() {
        let old = line(0.0, [0.0, 0.0], [0.5, 0.0]);
        let back = line(0.4, [0.2, 0.0], [-0.5, 0.0]);
        let here = DVec3::new(0.2, 0.0, 0.0);
        let flat = |_: &[[f64; 3]]| 0.01;
        let kept = keep(&old, &back, 0.4, here, flat, 0.05).expect("kept");
        assert!(kept[0][0] >= 0.4 && kept[0][1] > 0.19);
        // Riskier than the new one and over the threshold: take the new one.
        let risky_old = |p: &[[f64; 3]]| if p[1][1] > p[0][1] { 0.3 } else { 0.1 };
        assert!(keep(&old, &back, 0.4, here, risky_old, 0.05).is_none());
        // Not turning back, or off the last plan: take the new one.
        let on = line(0.4, [0.2, 0.0], [0.5, 0.1]);
        assert!(keep(&old, &on, 0.4, here, flat, 0.05).is_none());
        let off = DVec3::new(0.2, 0.5, 0.0);
        assert!(keep(&old, &back, 0.4, off, flat, 0.05).is_none());
    }
}
