//! People who give way by waiting: a person stands while the robot is
//! close in front of them, and walks on once it is not.
//!
//! Each mode of each tracked person is retimed along its own path: in
//! steps of `DT_S`, the person moves on by the step unless the robot (at
//! that time on its last plan) is within `reach_m` of them and within
//! `CONE_DEG` of the way they walk; then they wait. The robot plans on
//! people who stand for it where its last plan meets them (as the THÖR
//! benchmark's `step_aside` plans on people who step aside).

use glam::DVec3;
use robot_stack::foresight::{ForecastSet, TimedState, TrajectoryMode};

const DT_S: f64 = 0.1;
/// How far either side of the way a person walks they still see the robot
/// as in their way.
const CONE_DEG: f64 = 70.0;

/// Retime `forecast`'s people as standing for the robot at `robot(t)`.
pub(crate) fn give_way(forecast: &mut ForecastSet, reach_m: f64, robot: impl Fn(f64) -> DVec3) {
    let cos_cone = CONE_DEG.to_radians().cos();
    for agent in &mut forecast.agents {
        for mode in &mut agent.modes {
            *mode = waiting(mode, reach_m, cos_cone, &robot);
        }
    }
}

fn waiting(
    mode: &TrajectoryMode,
    reach_m: f64,
    cos_cone: f64,
    robot: &impl Fn(f64) -> DVec3,
) -> TrajectoryMode {
    let (Some(first), Some(last)) = (mode.states.first(), mode.states.last()) else {
        return mode.clone();
    };
    let (start, end) = (first.t_s, last.t_s);
    let mut states = Vec::new();
    // `along`: how far along its own timing the person has got.
    let (mut t, mut along) = (start, start);
    loop {
        let at = mode.position_at(along).unwrap_or(first.position_m);
        let ahead = mode.position_at(along + DT_S).unwrap_or(at);
        let walking = (ahead - at).truncate();
        let to_robot = (robot(t) - at).truncate();
        let d = to_robot.length();
        let stands = walking.length() > 1e-6
            && d < reach_m
            && walking.normalize().dot(to_robot) > d * cos_cone;
        let velocity = if stands {
            DVec3::ZERO
        } else {
            (ahead - at) / DT_S
        };
        states.push(TimedState {
            t_s: t,
            position_m: at,
            velocity_mps: velocity,
        });
        if t >= end - 1e-9 {
            break;
        }
        let dt = DT_S.min(end - t);
        t += dt;
        if !stands {
            along += dt;
        }
    }
    TrajectoryMode {
        probability: mode.probability,
        states,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robot_stack::foresight::AgentForecast;

    fn walker() -> ForecastSet {
        // At 1 m/s along +x from the origin, for 4 s.
        let states = (0..=40)
            .map(|k| {
                let t = f64::from(k) * 0.1;
                TimedState {
                    t_s: t,
                    position_m: DVec3::new(t, 0.0, 0.0),
                    velocity_mps: DVec3::X,
                }
            })
            .collect();
        ForecastSet {
            created_at_s: 0.0,
            horizon_s: 4.0,
            agents: vec![AgentForecast {
                agent_id: 0,
                radius_m: 0.2,
                half_height_m: 0.0,
                sigma0_m: 0.1,
                sigma_growth_mps: 0.0,
                modes: vec![TrajectoryMode {
                    probability: 1.0,
                    states,
                }],
            }],
        }
    }

    #[test]
    fn stands_for_a_robot_in_front_and_not_for_one_behind() {
        let mut ahead = walker();
        give_way(&mut ahead, 0.8, |_| DVec3::new(2.0, 0.0, 0.0));
        let at = ahead.agents[0].modes[0].position_at(4.0).expect("position");
        // Walks until 0.8 m short of the robot, then stands.
        assert!((at.x - 1.2).abs() < 0.11, "stood at {at}");

        let mut behind = walker();
        give_way(&mut behind, 0.8, |_| DVec3::new(-0.5, 0.0, 0.0));
        let at = behind.agents[0].modes[0]
            .position_at(4.0)
            .expect("position");
        assert!((at.x - 4.0).abs() < 1e-6, "walked to {at}");
    }
}
