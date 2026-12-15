//! Whether people give way, learnt from watching them (`nav_brain
//! --learn-give-way`): how close in front of a person the robot has to be
//! before they stand for it, for `support/give_way.rs` to plan on.
//!
//! An encounter is a tracked person, who has walked in the last
//! [`MEMORY_S`], having the robot within [`CONE_DEG`] of the way they last
//! walked and within [`MAX_M`]. It ends, once the robot is out of that,
//! as one of:
//! - **stood**: the person stood (under [`STANDING_MPS`] for [`SETTLED_S`];
//!   a tracker's speed dips for a frame or two) with the robot at least
//!   [`NEAR_M`] away (nearer, they are more likely touching it, or one
//!   track with it); the robot's distance then is kept;
//! - **passed**: they walked on (over [`WALKING_MPS`]) to within
//!   [`NEAR_M`] of the robot;
//! - neither (not counted).
//!
//! Of the last [`KEPT`] counted, with [`MIN_STOOD`] or more stood and at
//! least twice as many stood as passed, the reach learnt is the lower
//! quartile of the distances people stood at; otherwise 0 (people who do
//! not give way, as the planner assumes without it). Low, since too far is
//! worse than too near: told people stand within 0.88 m when it is 0.8 m,
//! the brain took 77 s a run, told 0.7 m 63 s, told 0.8 m 58 s (the
//! tracked distances read 0.05-0.09 m over the true ones there). On the true positions
//! of the TB3 sandbox's people (`results/tb3_people_compare.txt`) people who
//! give way at 0.8 m stood ~3 times a run (at 0.5-0.75 m) and passed none;
//! people who do not stood none and passed ~5 times a run.
//!
//! With a memory file (`--give-way-memory FILE`) the encounters are read
//! from it at the start and written to it as they end, so that a robot
//! keeps what it learnt of the people where it works from one run to the
//! next: one run gives it only a few.

use std::collections::{HashMap, VecDeque};

/// A person's way: how far either side of it they see the robot as in it
/// (as `give_way.rs`'s people).
const CONE_DEG: f64 = 70.0;
/// Farther than this, a person is not standing for the robot.
const MAX_M: f64 = 1.5;
const WALKING_MPS: f64 = 0.3;
const STANDING_MPS: f64 = 0.15;
/// How long a track has to stay under [`STANDING_MPS`] to be standing.
const SETTLED_S: f64 = 0.5;
const NEAR_M: f64 = 0.4;
/// How long after they last walked a standing person's way is remembered.
const MEMORY_S: f64 = 5.0;
/// Encounters remembered.
const KEPT: usize = 50;
const MIN_STOOD: usize = 3;

/// One tracked person this frame: id, position and velocity (x, y).
pub(crate) type Seen = (u64, [f64; 2], [f64; 2]);

/// How an encounter ended: `Some(d)` stood with the robot `d` m away,
/// `None` passed.
type Outcome = Option<f64>;

#[derive(Default)]
pub(crate) struct Yielding {
    /// Each track's last walking direction (unit) and when.
    way: HashMap<u64, ([f64; 2], f64)>,
    /// Since when each slow track has been under [`STANDING_MPS`].
    slow_since: HashMap<u64, f64>,
    /// Each track's encounter going on, and how it has gone so far.
    open: HashMap<u64, Option<Outcome>>,
    ended: VecDeque<Outcome>,
    memory: Option<std::path::PathBuf>,
}

impl Yielding {
    /// Learning from nothing, or from what `memory` holds (and keeping it
    /// there).
    pub(crate) fn new(memory: Option<std::path::PathBuf>) -> Self {
        let mut y = Self {
            memory,
            ..Self::default()
        };
        if let Some(text) = y
            .memory
            .as_ref()
            .and_then(|m| std::fs::read_to_string(m).ok())
        {
            let v: serde_json::Value = serde_json::from_str(&text).unwrap_or_default();
            y.ended = v["encounters"]
                .as_array()
                .into_iter()
                .flatten()
                .map(serde_json::Value::as_f64)
                .collect();
        }
        y
    }

    fn save(&self) {
        let Some(m) = &self.memory else { return };
        let v = serde_json::json!({
            "encounters": self.ended,
            "about": "distance (m) to the robot where a person stood for it; null: walked on past",
        });
        if let Err(e) = std::fs::write(m, v.to_string()) {
            eprintln!("nav_brain: cannot write {}: {e}", m.display());
        }
    }

    /// Encounters counted (stood, passed).
    pub(crate) fn counts(&self) -> (usize, usize) {
        let stood = self.ended.iter().filter(|o| o.is_some()).count();
        (stood, self.ended.len() - stood)
    }

    /// Adds this frame's people at `t` (s), the robot at `robot`.
    pub(crate) fn observe(&mut self, people: &[Seen], robot: [f64; 2], t: f64) {
        let cos_cone = CONE_DEG.to_radians().cos();
        let mut in_one = Vec::new();
        for &(id, p, v) in people {
            let speed = v[0].hypot(v[1]);
            if speed > WALKING_MPS {
                self.way.insert(id, ([v[0] / speed, v[1] / speed], t));
            }
            let settled = if speed < STANDING_MPS {
                t - *self.slow_since.entry(id).or_insert(t) >= SETTLED_S
            } else {
                self.slow_since.remove(&id);
                false
            };
            let Some(&(way, when)) = self.way.get(&id) else {
                continue;
            };
            let to = [robot[0] - p[0], robot[1] - p[1]];
            let d = to[0].hypot(to[1]);
            if t - when > MEMORY_S || d >= MAX_M || way[0] * to[0] + way[1] * to[1] <= d * cos_cone
            {
                continue;
            }
            in_one.push(id);
            let so_far = self.open.entry(id).or_insert(None);
            if so_far.is_none() {
                if settled && d >= NEAR_M {
                    *so_far = Some(Some(d));
                } else if speed > WALKING_MPS && d < NEAR_M {
                    *so_far = Some(None);
                }
            }
        }
        let over: Vec<u64> = self
            .open
            .keys()
            .filter(|id| !in_one.contains(id))
            .copied()
            .collect();
        let mut changed = false;
        for id in over {
            if let Some(Some(outcome)) = self.open.remove(&id) {
                self.ended.push_back(outcome);
                if self.ended.len() > KEPT {
                    self.ended.pop_front();
                }
                changed = true;
            }
        }
        if changed {
            self.save();
        }
        self.way.retain(|_, (_, when)| t - *when <= MEMORY_S);
        let way = &self.way;
        self.slow_since.retain(|id, _| way.contains_key(id));
    }

    /// How close in front of people the robot has to be for them to stand
    /// (m), 0 if they have not been seen to.
    pub(crate) fn reach_m(&self) -> f64 {
        let (stood, passed) = self.counts();
        if stood < MIN_STOOD || stood < 2 * passed {
            return 0.0;
        }
        let mut at: Vec<f64> = self.ended.iter().flatten().copied().collect();
        at.sort_by(f64::total_cmp);
        at[at.len() / 4]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// People walking one after another at 0.8 m/s along +x from x = -3
    /// towards a robot standing at the origin, for 30 s; each stands
    /// while within `reach` of it (0: never) for 2 s, then turns away.
    fn watch(y: &mut Yielding, reach: f64) {
        let (mut x, mut id, mut stood_s) = (-3.0, 0_u64, 0.0);
        for k in 0..300 {
            let t = f64::from(k) * 0.1;
            let stands = -x < reach;
            let v = if stands { 0.0 } else { 0.8 };
            y.observe(&[(id, [x, 0.0], [v, 0.0])], [0.0, 0.0], t);
            x += v * 0.1;
            stood_s += if stands { 0.1 } else { 0.0 };
            if x > -0.1 || stood_s > 2.0 {
                // Gone past or away: the next person.
                (x, id, stood_s) = (-3.0, id + 1, 0.0);
            }
        }
    }

    #[test]
    fn learns_how_close_people_stand_for_the_robot() {
        let mut yields = Yielding::default();
        watch(&mut yields, 0.8);
        let reach = yields.reach_m();
        assert!((0.6..=0.8).contains(&reach), "{reach}");

        let mut walks_on = Yielding::default();
        watch(&mut walks_on, 0.0);
        assert_eq!(walks_on.reach_m(), 0.0);
        assert!(walks_on.counts().1 >= 3);
    }

    #[test]
    fn keeps_what_it_learnt_in_its_memory_file() {
        let file = std::env::temp_dir().join(format!("yielding-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&file);
        let mut y = Yielding::new(Some(file.clone()));
        watch(&mut y, 0.8);
        let again = Yielding::new(Some(file.clone()));
        let _ = std::fs::remove_file(&file);
        assert!(again.reach_m() > 0.0);
        assert_eq!(again.counts(), y.counts());
    }
}
