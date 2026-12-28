//! People out of sight are not gone (`nav_brain --remember S`): someone who
//! was walking when the laser lost them is taken to walk on where they
//! cannot be seen, turning before the walls as anyone else
//! (`support/turn.rs`), for up to S seconds. A track that coasts goes
//! straight on instead, through the wall its person turned at, and is dropped
//! soon after; the person then comes back out from behind a pillar as
//! someone new, two metres away.
//!
//! A way they may have gone is ruled out once the laser sees that nobody is
//! where it has them, and they are forgotten once all are, or once someone
//! new is seen by one of them.

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

use glam::DVec3;
use robot_stack::foresight::{AgentForecast, ForecastSet, TrajectoryMode};
use robot_stack::perception::Track3DSnapshot;

/// Slower than this a person is standing, not walking (m/s).
const WALKING_MPS: f64 = 0.4;
/// Over how long before they were lost their way is taken (s), and at least.
const WAY_S: (f64, f64) = (1.2, 0.5);
/// How long unseen a track is lost (s).
const UNSEEN_S: f64 = 0.3;
/// Someone new this near a way (m) is who went it.
const SAME_M: f64 = 0.8;
/// How far behind someone's middle the laser must see for them not to be
/// there (m), and how far to either side.
const BEHIND_M: f64 = 0.3;
const BESIDE_M: f64 = 0.15;
/// How fast it gets less sure where on their way they are (m/s), and the
/// most it is unsure (m).
const GROWTH_MPS: f64 = 0.08;
const UNSURE_M: f64 = 0.4;

/// Where someone was, how fast they went, and when.
type Seen = (f64, DVec3, DVec3);

struct Lost {
    since: f64,
    /// All they may do from when they were last seen on.
    agent: AgentForecast,
}

pub(crate) struct Memory {
    keep_s: f64,
    /// By track: where they were seen walking of late, one way.
    seen: HashMap<u64, Vec<Seen>>,
    /// By track: since when it is known.
    known: HashMap<u64, f64>,
    lost: HashMap<u64, Lost>,
}

impl Memory {
    pub(crate) fn new(keep_s: f64) -> Self {
        Self {
            keep_s,
            seen: HashMap::new(),
            known: HashMap::new(),
            lost: HashMap::new(),
        }
    }

    /// The tracks after a scan at `t` with `ranges` (all round, from -x on)
    /// from `eye`; `ways` is where someone may go from a place at a velocity,
    /// from a time on.
    pub(crate) fn observe(
        &mut self,
        tracks: &[Track3DSnapshot],
        t: f64,
        (eye, ranges): (DVec3, &[f64]),
        ways: impl Fn(u64, Seen) -> AgentForecast,
    ) {
        if self.keep_s <= 0.0 {
            return;
        }
        let at = |s: &Track3DSnapshot| DVec3::new(s.position[0], s.position[1], 0.0);
        for s in tracks.iter().filter(|s| s.updated_in_last_batch) {
            let (id, v) = (
                s.track_id.value(),
                DVec3::new(s.velocity[0], s.velocity[1], 0.0),
            );
            self.lost.remove(&id);
            self.known.entry(id).or_insert(t);
            let seen = self.seen.entry(id).or_default();
            if v.length() < WALKING_MPS || seen.last().is_some_and(|q| q.2.dot(v) < 0.0) {
                seen.clear();
            }
            if v.length() >= WALKING_MPS {
                seen.push((t, at(s), v));
                seen.retain(|q| t - q.0 <= WAY_S.0);
            }
        }
        let gone: Vec<u64> = self
            .seen
            .iter()
            .filter(|(_, w)| w.last().is_none_or(|q| t - q.0 > UNSEEN_S))
            .map(|(id, _)| *id)
            .collect();
        for id in gone {
            let way = self.seen.remove(&id).unwrap_or_default();
            let (Some(a), Some(b)) = (way.first(), way.last()) else {
                continue;
            };
            if b.0 - a.0 >= WAY_S.1 {
                let v = (b.1 - a.1) / (b.0 - a.0);
                let agent = ways(id, (b.0, b.1, v));
                self.lost.insert(id, Lost { since: b.0, agent });
            }
        }
        let known = &self.known;
        self.lost.retain(|_, l| {
            l.agent
                .modes
                .retain(|m| m.position_at(t).is_none_or(|p| !seen_empty(p, eye, ranges)));
            let found = tracks.iter().any(|s| {
                s.updated_in_last_batch
                    && known.get(&s.track_id.value()).is_some_and(|k| *k > l.since)
                    && l.agent.modes.iter().any(|m| {
                        m.position_at(t)
                            .is_some_and(|p| p.truncate().distance(at(s).truncate()) < SAME_M)
                    })
            });
            !l.agent.modes.is_empty() && !found && t - l.since <= self.keep_s
        });
        self.known
            .retain(|id, _| tracks.iter().any(|s| s.track_id.value() == *id));
    }

    /// Those out of sight into `forecast`, in place of their coasting tracks.
    pub(crate) fn add(&self, forecast: &mut ForecastSet) {
        let t = forecast.created_at_s;
        for (id, l) in &self.lost {
            forecast.agents.retain(|a| a.agent_id != *id);
            let share: f64 = l.agent.modes.iter().map(|m| m.probability).sum();
            let modes: Vec<TrajectoryMode> = l
                .agent
                .modes
                .iter()
                .map(|m| TrajectoryMode {
                    probability: m.probability / share,
                    states: m
                        .states
                        .iter()
                        .filter(|s| s.t_s >= t - 0.1)
                        .copied()
                        .collect(),
                })
                .filter(|m| !m.states.is_empty())
                .collect();
            if modes.is_empty() {
                continue;
            }
            forecast.agents.push(AgentForecast {
                sigma0_m: (l.agent.sigma0_m + GROWTH_MPS * (t - l.since)).min(UNSURE_M),
                modes,
                ..l.agent.clone()
            });
        }
    }
}

/// Whether the laser sees past where someone at `p` would stand.
pub(crate) fn seen_empty(p: DVec3, eye: DVec3, ranges: &[f64]) -> bool {
    let d = (p - eye).truncate();
    let far = d.length();
    if ranges.is_empty() || far < BODY_M {
        return false;
    }
    let beam = |a: f64| {
        let k = ((a + PI).rem_euclid(TAU) / TAU * ranges.len() as f64).round() as usize;
        ranges[k % ranges.len()]
    };
    let aside = (BESIDE_M / far).atan();
    [-aside, 0.0, aside]
        .iter()
        .all(|q| beam(d.y.atan2(d.x) + q) > far + BEHIND_M)
}

/// Nearer than this the robot itself is where they would be.
const BODY_M: f64 = 0.4;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_place_is_empty_when_the_laser_sees_past_it() {
        let p = DVec3::new(2.0, 0.0, 0.0);
        assert!(seen_empty(p, DVec3::ZERO, &[5.0; 360]));
        assert!(!seen_empty(p, DVec3::ZERO, &[1.0; 360]));
        // A pillar's edge hides one side of them.
        let mut half = [5.0; 360];
        half[180..190].fill(1.0);
        assert!(!seen_empty(p, DVec3::ZERO, &half));
    }
}
