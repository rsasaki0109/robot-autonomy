//! Which way someone who has just come into sight is walking
//! (`nav_brain --learn-ways N`): a track starts at a standstill and takes
//! three or four scans to have its person's velocity right, in which someone
//! who comes out from behind a pillar walks most of the way to the robot.
//! For a track's first N scans its forecast goes the ways people have been
//! seen walking where it is, each as likely as it was taken there and as
//! what the track has of a velocity so far fits it. Not the ways on which
//! they would have been seen before they were: where they would have been
//! then, the laser saw nobody.

use std::collections::{HashMap, VecDeque};

use glam::{DVec2, DVec3};
use robot_stack::foresight::{ForecastSet, TimedState, TrajectoryMode};
use robot_stack::perception::Track3DSnapshot;

use crate::memory::seen_empty;

/// Slower than this a person is standing, not walking (m/s).
const WALKING_MPS: f64 = 0.4;
/// The cells ways are learnt in (m), and how many directions are told apart.
const CELL_M: f64 = 0.2;
const TURNS: usize = 12;
/// Ways seen this near count (m).
const NEAR_M: f64 = 0.4;
/// Ways less likely than this are left out; one more likely than that is told.
const LEAST: f64 = 0.08;
const LIKELY: f64 = 0.5;
/// Unseen for longer (s), someone has just come into sight again.
const GAP_S: f64 = 0.3;
/// A new track's velocity is this sure at best (m/s): someone half hidden
/// seems to move as more of them shows.
const SURE_MPS: f64 = 0.4;

/// How long before someone came into sight scans tell where they were not
/// (s), and what each that does leaves of a way.
const BEFORE_S: f64 = 1.2;
const AGAINST: f64 = 0.1;

type Cell = (i64, i64);

/// A scan: when, where from, how far all round (from -x on).
type Scan = (f64, DVec3, Vec<f64>);

pub(crate) struct Ways {
    new_scans: u32,
    /// By cell and direction: how many walked it, and their velocities' sum.
    walked: HashMap<Cell, [(f64, DVec2); TURNS]>,
    /// The new tracks of the last scan: how sure of their velocity (m/s), and
    /// since when they are seen.
    new: HashMap<u64, (f64, f64)>,
    scans: VecDeque<Scan>,
    /// By track: since when, how often and when last it was seen without a gap.
    streak: HashMap<u64, (f64, u32, f64)>,
}

fn cell(p: DVec2) -> Cell {
    ((p.x / CELL_M).floor() as i64, (p.y / CELL_M).floor() as i64)
}

impl Ways {
    pub(crate) fn new(new_scans: f64) -> Self {
        Self {
            new_scans: new_scans as u32,
            walked: HashMap::new(),
            new: HashMap::new(),
            scans: VecDeque::new(),
            streak: HashMap::new(),
        }
    }

    /// The tracks after a scan: the settled ones teach the ways, the new
    /// ones will need them.
    pub(crate) fn observe(
        &mut self,
        tracks: &[Track3DSnapshot],
        t: f64,
        (eye, ranges): (DVec3, &[f64]),
    ) {
        if self.new_scans == 0 {
            return;
        }
        self.new.clear();
        self.streak
            .retain(|id, _| tracks.iter().any(|s| s.track_id.value() == *id));
        self.scans.push_back((t, eye, ranges.to_vec()));
        while self.scans.front().is_some_and(|s| t - s.0 > 2.0) {
            self.scans.pop_front();
        }
        for s in tracks {
            let v = DVec2::new(s.velocity[0], s.velocity[1]);
            let streak = self.streak.entry(s.track_id.value()).or_insert((t, 0, t));
            if s.updated_in_last_batch {
                if t - streak.2 > GAP_S {
                    *streak = (t, 0, t);
                }
                (streak.1, streak.2) = (streak.1 + 1, t);
            }
            if streak.1 <= self.new_scans {
                let sure = s.covariance[(3, 3)].max(s.covariance[(4, 4)]).sqrt();
                self.new
                    .insert(s.track_id.value(), (sure.max(SURE_MPS), streak.0));
            } else if s.updated_in_last_batch && v.length() > WALKING_MPS {
                let turn = v.to_angle().rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU;
                let k = (turn * TURNS as f64).round() as usize % TURNS;
                let at = cell(DVec2::new(s.position[0], s.position[1]));
                let way = &mut self.walked.entry(at).or_default()[k];
                *way = (way.0 + 1.0, way.1 + v);
            }
        }
    }

    /// The ways walked near `p`: how often, at what velocity.
    fn near(&self, p: DVec2) -> Vec<(f64, DVec2)> {
        let (n, (i, j)) = ((NEAR_M / CELL_M).ceil() as i64, cell(p));
        let mut sum = [(0.0, DVec2::ZERO); TURNS];
        for q in (-n..=n).flat_map(|a| (-n..=n).map(move |b| (i + a, j + b))) {
            for (s, w) in sum
                .iter_mut()
                .zip(self.walked.get(&q).into_iter().flatten())
            {
                *s = (s.0 + w.0, s.1 + w.1);
            }
        }
        sum.iter()
            .filter(|s| s.0 > 0.0)
            .map(|s| (s.0, s.1 / s.0))
            .collect()
    }

    /// The ways someone new, at a place with a velocity at a time, may be
    /// going, and how likely each is.
    fn likely(&self, (p, v, t): (DVec3, DVec2, f64), sure: f64, since: f64) -> Vec<(f64, DVec2)> {
        let back = |w: DVec2, s: f64| p + w.extend(0.0) * (s - t);
        let mut ways: Vec<(f64, DVec2)> = self
            .near(p.truncate())
            .into_iter()
            .map(|(n, w)| {
                let off = (v - w).length() / sure;
                let against = self
                    .scans
                    .iter()
                    .filter(|q| q.0 < since && since - q.0 <= BEFORE_S)
                    .filter(|q| seen_empty(back(w, q.0), q.1, &q.2))
                    .count();
                let fits = (-0.5 * off * off).exp() * AGAINST.powi(against as i32);
                (n * fits, w)
            })
            .collect();
        for least in [LEAST, 0.0] {
            let all: f64 = ways.iter().map(|w| w.0).sum();
            if all < 1e-6 {
                return Vec::new();
            }
            for w in &mut ways {
                w.0 /= all;
            }
            ways.retain(|w| w.0 > least);
        }
        ways
    }

    /// `seen` ([x, y, vx, vy] of each of `tracks` at `t`), the new ones at the
    /// velocity of the way they are likely going.
    pub(crate) fn told<'a>(
        &self,
        tracks: impl Iterator<Item = &'a Track3DSnapshot>,
        seen: &mut [[f64; 4]],
        t: f64,
    ) {
        for (s, q) in tracks.zip(seen) {
            let Some((sure, since)) = self.new.get(&s.track_id.value()) else {
                continue;
            };
            let now = (DVec3::new(q[0], q[1], 0.0), DVec2::new(q[2], q[3]), t);
            if let Some((_, w)) = self
                .likely(now, *sure, *since)
                .into_iter()
                .find(|w| w.0 > LIKELY)
            {
                (q[2], q[3]) = (w.x, w.y);
            }
        }
    }

    /// The new tracks' forecasts along the ways people walk where they are.
    pub(crate) fn split(&self, forecast: &mut ForecastSet) {
        for agent in &mut forecast.agents {
            let Some((sure, since)) = self.new.get(&agent.agent_id) else {
                continue;
            };
            let [mode] = agent.modes.as_slice() else {
                continue;
            };
            let Some(first) = mode.states.first().copied() else {
                continue;
            };
            let v = first.velocity_mps.truncate();
            let ways = self.likely((first.position_m, v, first.t_s), *sure, *since);
            if ways.is_empty() {
                continue;
            }
            agent.modes = ways
                .iter()
                .map(|(n, w)| going(mode, &first, *n, w.extend(0.0)))
                .collect();
        }
    }
}

/// `mode` from its first state on at `v`.
fn going(mode: &TrajectoryMode, first: &TimedState, probability: f64, v: DVec3) -> TrajectoryMode {
    let states = mode.states.iter().map(|s| TimedState {
        t_s: s.t_s,
        position_m: first.position_m + v * (s.t_s - first.t_s),
        velocity_mps: v,
    });
    TrajectoryMode {
        probability,
        states: states.collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ways_near_a_place_are_the_ones_walked_there() {
        let mut w = Ways::new(4.0);
        for (k, v, n) in [(0, DVec2::X * 0.8, 3.0), (6, DVec2::X * -0.8, 1.0)] {
            w.walked.entry(cell(DVec2::ZERO)).or_default()[k] = (n, v * n);
        }
        let near = w.near(DVec2::new(0.3, 0.1));
        assert_eq!(near.len(), 2);
        assert!((near[0].1 - DVec2::X * 0.8).length() < 1e-9 && near[0].0 > near[1].0);
        assert!(w.near(DVec2::new(2.0, 0.0)).is_empty());
    }
}
