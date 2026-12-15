//! People do not walk into walls: a walking person's forecast turns where
//! it would come within reach of one.
//!
//! Each mode is followed step by step from its first state at its first
//! velocity. Where the next step would bring the person within reach of a
//! wall (`near_wall`), they turn: to a side where people have been seen
//! walking (`walked`, half a metre on), each such side as a mode of its
//! own; with none, back the way they came; and if that is blocked too,
//! they stand. A person walking a lane to its end turns back, as the
//! people in the TB3 sandbox do, instead of walking on into the wall and
//! out of the robot's way.

use glam::DVec3;
use robot_stack::foresight::{ForecastSet, TimedState, TrajectoryMode};

/// Slower than this a person is standing, not walking (as `flow.rs`).
const WALKING_MPS: f64 = 0.3;
/// How far ahead a way is looked at before turning to it (m).
const LOOK_M: f64 = 0.5;
/// Most modes a person's forecast is split into.
const MAX_MODES: usize = 4;

/// One way a person may go: its probability, states so far, where they
/// are and how fast they go.
struct Way {
    probability: f64,
    states: Vec<TimedState>,
    at: DVec3,
    velocity: DVec3,
}

/// Turns `forecast`'s walking people where they would walk into a wall.
pub(crate) fn turn_at_walls(
    forecast: &mut ForecastSet,
    near_wall: &impl Fn(DVec3) -> bool,
    walked: &impl Fn(DVec3) -> bool,
) {
    for agent in &mut forecast.agents {
        let modes = agent
            .modes
            .iter()
            .flat_map(|m| turned(m, near_wall, walked))
            .collect();
        agent.modes = modes;
    }
}

fn turned(
    mode: &TrajectoryMode,
    near_wall: &impl Fn(DVec3) -> bool,
    walked: &impl Fn(DVec3) -> bool,
) -> Vec<TrajectoryMode> {
    let Some(first) = mode.states.first() else {
        return vec![mode.clone()];
    };
    if mode.states.len() < 2 || first.velocity_mps.truncate().length() < WALKING_MPS {
        return vec![mode.clone()];
    }
    let mut ways = vec![Way {
        probability: mode.probability,
        states: vec![*first],
        at: first.position_m,
        velocity: first.velocity_mps,
    }];
    let mut turned_any = false;
    for pair in mode.states.windows(2) {
        let (t, dt) = (pair[1].t_s, pair[1].t_s - pair[0].t_s);
        let mut next = Vec::with_capacity(ways.len());
        for way in ways {
            let ahead = way.at + way.velocity * dt;
            let turns = if way.velocity.length() > 0.0 && near_wall(ahead) && !near_wall(way.at) {
                turned_any = true;
                headings(way.at, way.velocity, near_wall, walked)
            } else {
                vec![way.velocity]
            };
            // Split only while there is room for more modes.
            let turns = if turns.len() > 1 && next.len() + turns.len() > MAX_MODES {
                turns[..1].to_vec()
            } else {
                turns
            };
            let share = way.probability / turns.len() as f64;
            for v in turns {
                let at = way.at + v * dt;
                let mut states = way.states.clone();
                states.push(TimedState {
                    t_s: t,
                    position_m: at,
                    velocity_mps: v,
                });
                next.push(Way {
                    probability: share,
                    states,
                    at,
                    velocity: v,
                });
            }
        }
        ways = next;
    }
    if !turned_any {
        return vec![mode.clone()];
    }
    ways.into_iter()
        .map(|w| TrajectoryMode {
            probability: w.probability,
            states: w.states,
        })
        .collect()
}

/// Where a person at `at` going `v` turns before a wall: the open sides
/// people walk, else back, else nowhere (standing).
fn headings(
    at: DVec3,
    v: DVec3,
    near_wall: &impl Fn(DVec3) -> bool,
    walked: &impl Fn(DVec3) -> bool,
) -> Vec<DVec3> {
    let open = |h: DVec3| {
        let p = at + h.normalize() * LOOK_M;
        !near_wall(p)
    };
    let sides: Vec<DVec3> = [DVec3::new(-v.y, v.x, v.z), DVec3::new(v.y, -v.x, v.z)]
        .into_iter()
        .filter(|h| open(*h) && walked(at + h.normalize() * LOOK_M))
        .collect();
    if !sides.is_empty() {
        sides
    } else if open(-v) {
        vec![-v]
    } else {
        vec![DVec3::ZERO]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robot_stack::foresight::AgentForecast;

    /// At 0.8 m/s along +x from the origin, every 0.1 s for 6 s.
    fn walker() -> ForecastSet {
        let states = (0..=60)
            .map(|k| {
                let t = f64::from(k) * 0.1;
                TimedState {
                    t_s: t,
                    position_m: DVec3::new(0.8 * t, 0.0, 0.0),
                    velocity_mps: DVec3::new(0.8, 0.0, 0.0),
                }
            })
            .collect();
        ForecastSet {
            created_at_s: 0.0,
            horizon_s: 6.0,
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
    fn a_person_walking_to_a_wall_turns_back() {
        // A wall at x = 2.35: within 0.35 m of it from x = 2.0.
        let mut f = walker();
        turn_at_walls(&mut f, &|p: DVec3| p.x > 2.0, &|_| false);
        let modes = &f.agents[0].modes;
        assert_eq!(modes.len(), 1);
        let end = modes[0].position_at(6.0).expect("position");
        // To x = 2.0 at 2.5 s, then back for 3.5 s.
        assert!((end.x - (2.0 - 0.8 * 3.5)).abs() < 0.1, "{end}");
    }

    #[test]
    fn at_a_corner_people_walk_it_goes_both_ways_they_do() {
        let mut f = walker();
        // People walk the cross corridor along x = 2 (|x - 2| < 0.3).
        turn_at_walls(&mut f, &|p: DVec3| p.x > 2.3, &|p: DVec3| {
            (p.x - 2.0).abs() < 0.3
        });
        let modes = &f.agents[0].modes;
        assert_eq!(modes.len(), 2, "{modes:?}");
        for m in modes {
            assert!((m.probability - 0.5).abs() < 1e-9);
            let end = m.position_at(6.0).expect("position");
            assert!(end.y.abs() > 1.5 && end.x < 2.3, "{end}");
        }
    }

    #[test]
    fn a_person_walking_away_from_walls_is_left_alone() {
        let mut f = walker();
        let before = f.clone();
        turn_at_walls(&mut f, &|p: DVec3| p.x > 10.0, &|_| true);
        assert_eq!(f, before);
    }
}
