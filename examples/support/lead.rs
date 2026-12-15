//! Room ahead of a walking person (`nav_brain --lead-s L`): each person
//! walking (over [`WALKING_MPS`]) also stands, at every time, where they
//! will be `L / 2` and `L` seconds later. A plan then crosses a person's
//! way only if it is clear of it for `L` seconds after, and otherwise
//! waits short of it: it does not arrive at a lane just ahead of its
//! person, as a robot that is slow to stop and turn cannot get out again.

use robot_stack::foresight::{AgentForecast, ForecastSet, TimedState, TrajectoryMode};

/// Slower tracks are standing, with nothing ahead of them.
const WALKING_MPS: f64 = 0.3;
/// Copies' ids start here (tracks' ids are far below it).
const COPY_ID: u64 = 1 << 40;

/// `mode` as it will be `lead_s` later: each state moved that much earlier.
fn ahead(mode: &TrajectoryMode, lead_s: f64) -> TrajectoryMode {
    TrajectoryMode {
        probability: mode.probability,
        states: mode
            .states
            .iter()
            .map(|s| TimedState {
                t_s: s.t_s - lead_s,
                ..*s
            })
            .collect(),
    }
}

/// Add to `forecast` each walking person as they will be `lead_s / 2` and
/// `lead_s` later.
pub(crate) fn lead(forecast: &mut ForecastSet, lead_s: f64) {
    if lead_s <= 0.0 {
        return;
    }
    let walking = |a: &AgentForecast| {
        a.modes.iter().any(|m| {
            m.states
                .first()
                .is_some_and(|s| s.velocity_mps.truncate().length() > WALKING_MPS)
        })
    };
    let copies: Vec<AgentForecast> = forecast
        .agents
        .iter()
        .filter(|a| walking(a))
        .flat_map(|a| {
            [0.5, 1.0]
                .into_iter()
                .enumerate()
                .map(move |(k, f)| AgentForecast {
                    agent_id: COPY_ID + 2 * a.agent_id + k as u64,
                    modes: a.modes.iter().map(|m| ahead(m, lead_s * f)).collect(),
                    ..a.clone()
                })
        })
        .collect();
    forecast.agents.extend(copies);
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use robot_stack::foresight::WorldForecast;

    #[test]
    fn a_walking_person_also_stands_where_they_are_going() {
        let walker = |id, v: f64| AgentForecast {
            agent_id: id,
            radius_m: 0.25,
            sigma0_m: 0.05,
            sigma_growth_mps: 0.05,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: (0..=60)
                    .map(|k| {
                        let t = 0.1 * f64::from(k);
                        TimedState {
                            t_s: t,
                            position_m: DVec3::new(v * t, 0.0, 0.0),
                            velocity_mps: DVec3::new(v, 0.0, 0.0),
                        }
                    })
                    .collect(),
            }],
            half_height_m: 0.0,
        };
        let mut f = ForecastSet {
            created_at_s: 0.0,
            horizon_s: 6.0,
            agents: vec![walker(1, 0.8), walker(2, 0.0)],
        };
        lead(&mut f, 1.0);
        assert_eq!(
            f.agents.len(),
            4,
            "two copies of the walker, none of the one standing"
        );
        // 0.8 m ahead of the walker at t = 0: clear without, not with.
        let ahead_of_them = DVec3::new(0.8, 0.0, 0.0);
        let p = f.collision_probability(ahead_of_them, 0.2, 0.0);
        assert!(p > 0.5, "{p}");
        f.agents.truncate(2);
        let p = f.collision_probability(ahead_of_them, 0.2, 0.0);
        assert!(p < 0.05, "{p}");
    }
}
