//! Someone who has just stopped may set off again (`nav_brain --restart S`):
//! a person who walked within the last S seconds and is now well below their
//! pace is forecast to stay, to go on, back, or to either side, each as
//! likely, instead of standing for good. A track slows down over about half
//! a second when its person stops or turns round at once, so it does not
//! tell which they are doing.

use std::collections::HashMap;

use glam::DVec3;
use robot_stack::foresight::{ForecastSet, TimedState, TrajectoryMode};

/// Slower than this a person is standing, not walking (m/s).
const WALKING_MPS: f64 = 0.4;
/// Below this share of their pace they may be stopping.
const SLOWED: f64 = 0.6;
/// How long someone must have been seen walking for their pace (s).
const SEEN_S: f64 = 0.8;

/// How each tracked person walked in the last `since_s`: by track, when and
/// at what velocity.
pub(crate) struct Restart {
    since_s: f64,
    walked: HashMap<u64, Vec<(f64, DVec3)>>,
}

impl Restart {
    pub(crate) fn new(since_s: f64) -> Self {
        Self {
            since_s,
            walked: HashMap::new(),
        }
    }

    /// `people` (track, velocity) as seen at `t`; what is older is
    /// forgotten.
    pub(crate) fn observe(&mut self, people: impl Iterator<Item = (u64, DVec3)>, t: f64) {
        for (id, v) in people.filter(|p| p.1.length() > WALKING_MPS) {
            self.walked.entry(id).or_default().push((t, v));
        }
        self.walked.retain(|_, w| {
            w.retain(|q| t - q.0 < self.since_s);
            !w.is_empty()
        });
    }

    /// The velocity they walked at before they slowed down: their middle
    /// speed, the way they last went at about it.
    fn pace(&self, id: u64) -> Option<DVec3> {
        let w = self.walked.get(&id)?;
        if w.last()?.0 - w.first()?.0 < SEEN_S {
            return None;
        }
        let mut speeds: Vec<f64> = w.iter().map(|q| q.1.length()).collect();
        speeds.sort_by(f64::total_cmp);
        let pace = speeds[speeds.len() / 2];
        let last = w.iter().rev().find(|q| q.1.length() >= 0.9 * pace)?;
        Some(last.1.normalize() * pace)
    }

    /// Splits the forecast of whoever has slowed down into the ways they may go.
    pub(crate) fn split(&self, forecast: &mut ForecastSet) {
        for agent in &mut forecast.agents {
            let Some(w) = self.pace(agent.agent_id) else {
                continue;
            };
            let [mode] = agent.modes.as_slice() else {
                continue;
            };
            let Some(first) = mode.states.first().copied() else {
                continue;
            };
            if first.velocity_mps.length() >= SLOWED * w.length() {
                continue;
            }
            let side = DVec3::new(-w.y, w.x, 0.0);
            let ways = [DVec3::ZERO, w, -w, side, -side];
            agent.modes = ways
                .iter()
                .map(|v| TrajectoryMode {
                    probability: 1.0 / ways.len() as f64,
                    states: mode
                        .states
                        .iter()
                        .map(|s| TimedState {
                            t_s: s.t_s,
                            position_m: first.position_m + *v * (s.t_s - first.t_s),
                            velocity_mps: *v,
                        })
                        .collect(),
                })
                .collect();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robot_stack::foresight::AgentForecast;

    fn at(v: DVec3) -> ForecastSet {
        ForecastSet {
            created_at_s: 0.0,
            horizon_s: 2.0,
            agents: vec![AgentForecast {
                agent_id: 7,
                radius_m: 0.2,
                half_height_m: 0.0,
                sigma0_m: 0.1,
                sigma_growth_mps: 0.0,
                modes: vec![TrajectoryMode {
                    probability: 1.0,
                    states: (0..=20)
                        .map(|k| TimedState {
                            t_s: f64::from(k) * 0.1,
                            position_m: v * f64::from(k) * 0.1,
                            velocity_mps: v,
                        })
                        .collect(),
                }],
            }],
        }
    }

    fn seen(until: f64) -> Restart {
        let mut r = Restart::new(4.0);
        for k in 0..=20 {
            let v = if k <= 10 { DVec3::X * 0.8 } else { DVec3::ZERO };
            r.observe([(7, v)].into_iter(), f64::from(k) * 0.1);
        }
        r.observe([(7, DVec3::ZERO)].into_iter(), until);
        r
    }

    #[test]
    fn someone_who_stopped_may_come_back() {
        let mut f = at(DVec3::ZERO);
        let risk = |f: &ForecastSet| {
            f.agents[0].collision_probability(0.0, DVec3::new(-0.8, 0.0, 0.0), 0.0, 1.0)
        };
        assert!(risk(&f) < 0.01);
        seen(2.0).split(&mut f);
        assert_eq!(f.agents[0].modes.len(), 5);
        assert!(risk(&f) > 0.1, "{}", risk(&f));
    }

    #[test]
    fn someone_who_walks_on_or_has_long_stood_is_left_alone() {
        for (v, until) in [(DVec3::X * 0.8, 2.0), (DVec3::ZERO, 6.0)] {
            let (mut f, before) = (at(v), at(v));
            seen(until).split(&mut f);
            assert_eq!(f, before);
        }
    }
}
