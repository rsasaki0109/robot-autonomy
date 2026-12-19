//! What `thor_crossing` and `thor_replay` share: THÖR runs, the room from
//! where people walked, and one crossing.

#![allow(dead_code)]

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

use glam::DVec3;
use robot_stack::foresight::{
    AgentForecast, AgentTrack, ConstantVelocityForecaster, ForecastSet, Forecaster, ForesightError,
    Provenance, TimedState, TrajectoryMode,
};
use robot_stack::navigation::{
    KinematicLimits, NavProblem, SpaceTimeAstar, StepAside, Trajectory3, VoxelGrid,
};

pub(crate) const FRAME_DT_S: f64 = 0.4;
pub(crate) const ROBOT_RADIUS_M: f64 = 0.25;
pub(crate) const PED_RADIUS_M: f64 = 0.25;
pub(crate) const MAX_EPISODE_S: f64 = 40.0;
pub(crate) const CELL_M: f64 = 0.4;
pub(crate) const RUNS: [&str; 13] = [
    "Exp_1_run_1",
    "Exp_1_run_2",
    "Exp_1_run_3",
    "Exp_1_run_4",
    "Exp_2_run_1",
    "Exp_2_run_2",
    "Exp_2_run_3",
    "Exp_2_run_4",
    "Exp_2_run_5",
    "Exp_3_run_1",
    "Exp_3_run_2",
    "Exp_3_run_3",
    "Exp_3_run_4",
];

/// Recorded people of one run: id -> (time, position), sorted by time.
pub(crate) struct Run {
    pub(crate) people: BTreeMap<i64, Vec<(f64, DVec3)>>,
    pub(crate) end_s: f64,
}

impl Run {
    pub(crate) fn load(text: &str) -> Self {
        let mut people: BTreeMap<i64, Vec<(f64, DVec3)>> = BTreeMap::new();
        let mut end_s: f64 = 0.0;
        for line in text.lines().skip(1) {
            let f: Vec<&str> = line.split(',').collect();
            if f.len() < 5 || f[2] == "Velodyne" {
                continue;
            }
            let (Ok(t), Ok(id), Ok(x), Ok(y)) = (
                f[0].parse::<f64>(),
                f[1].parse::<i64>(),
                f[3].parse::<f64>(),
                f[4].parse::<f64>(),
            ) else {
                continue;
            };
            end_s = end_s.max(t);
            people
                .entry(id)
                .or_default()
                .push((t, DVec3::new(x, y, 0.0)));
        }
        Self { people, end_s }
    }

    pub(crate) fn position(track: &[(f64, DVec3)], t: f64) -> Option<DVec3> {
        let (first, last) = (track.first()?, track.last()?);
        if t < first.0 || t > last.0 {
            return None;
        }
        if track.len() == 1 {
            return Some(first.1);
        }
        let i = track
            .partition_point(|p| p.0 <= t)
            .min(track.len() - 1)
            .max(1);
        let (a, b) = (track[i - 1], track[i]);
        if b.0 - a.0 > 1.5 * FRAME_DT_S {
            return None;
        }
        Some(if b.0 <= a.0 {
            b.1
        } else {
            a.1.lerp(b.1, ((t - a.0) / (b.0 - a.0)).clamp(0.0, 1.0))
        })
    }

    pub(crate) fn present(&self, t: f64) -> Vec<DVec3> {
        self.people
            .values()
            .filter_map(|tr| Self::position(tr, t))
            .collect()
    }

    /// The last 3.2 s of everyone seen now; with `still`, every
    /// observation is moved to where they are now (no motion to forecast).
    pub(crate) fn tracks(&self, now: f64, still: bool) -> Vec<AgentTrack> {
        self.tracks_shifted(now, still, |_, _| DVec3::ZERO)
    }

    /// [`Run::tracks`], each observation of person `id` at `t` moved by
    /// `shift(id, t)`: where people were who stepped aside.
    pub(crate) fn tracks_shifted(
        &self,
        now: f64,
        still: bool,
        shift: impl Fn(i64, f64) -> DVec3,
    ) -> Vec<AgentTrack> {
        self.people
            .iter()
            .filter_map(|(id, tr)| {
                let mut history: Vec<TimedState> = tr
                    .iter()
                    .filter(|(t, _)| *t <= now + 1e-9 && *t > now - 8.0 * FRAME_DT_S + 1e-9)
                    .map(|(t, p)| TimedState {
                        t_s: *t,
                        position_m: *p + shift(*id, *t),
                        velocity_mps: DVec3::ZERO,
                    })
                    .collect();
                let last = history.last()?.position_m;
                if (history.last()?.t_s - now).abs() > 1e-6 || history.len() < 2 {
                    return None;
                }
                if still {
                    for s in &mut history {
                        s.position_m = last;
                    }
                }
                Some(AgentTrack {
                    agent_id: *id as u64,
                    radius_m: PED_RADIUS_M,
                    history,
                })
            })
            .collect()
    }
}

/// Free space: cells people walked through in any run of the experiment.
pub(crate) fn free_space(runs: &[&Run]) -> HashSet<(i64, i64)> {
    let mut free = HashSet::new();
    walked(runs, &mut free);
    // Keep the largest connected part: crossings must be possible.
    let mut best: HashSet<(i64, i64)> = HashSet::new();
    let mut seen: HashSet<(i64, i64)> = HashSet::new();
    for &c in &free {
        if seen.contains(&c) {
            continue;
        }
        let mut part = HashSet::from([c]);
        let mut stack = vec![c];
        seen.insert(c);
        while let Some((x, y)) = stack.pop() {
            for n in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)] {
                if free.contains(&n) && seen.insert(n) {
                    part.insert(n);
                    stack.push(n);
                }
            }
        }
        if part.len() > best.len() {
            best = part;
        }
    }
    best
}

fn walked(runs: &[&Run], free: &mut HashSet<(i64, i64)>) {
    for r in runs {
        for tr in r.people.values() {
            for (_, p) in tr {
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        let c = (
                            ((p.x + f64::from(dx) * 0.3) / CELL_M).floor() as i64,
                            ((p.y + f64::from(dy) * 0.3) / CELL_M).floor() as i64,
                        );
                        free.insert(c);
                    }
                }
            }
        }
    }
}

/// The map: a 0.4 m grid over the walked space, walls elsewhere; and two
/// crossings, along the walked space and across it.
pub(crate) fn room(free: &HashSet<(i64, i64)>) -> (Arc<VoxelGrid>, [DVec3; 4]) {
    let (x0, x1) = (
        free.iter().map(|c| c.0).min().unwrap_or(0) - 1,
        free.iter().map(|c| c.0).max().unwrap_or(0) + 1,
    );
    let (y0, y1) = (
        free.iter().map(|c| c.1).min().unwrap_or(0) - 1,
        free.iter().map(|c| c.1).max().unwrap_or(0) + 1,
    );
    let dims = [(x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize, 1];
    let origin = DVec3::new(x0 as f64 * CELL_M, y0 as f64 * CELL_M, 0.0);
    let mut map = VoxelGrid::new(origin, CELL_M, dims).expect("grid");
    for ix in 0..dims[0] {
        for iy in 0..dims[1] {
            let c = (x0 + ix as i64, y0 + iy as i64);
            map.set_occupied_cell([ix, iy, 0], !free.contains(&c));
        }
    }
    // Crossing points: along the walked space's long axis and across it,
    // at cells with free space 0.8 m around them.
    let centres: Vec<DVec3> = free
        .iter()
        .filter(|c| (-2..=2).all(|dx| (-2..=2).all(|dy| free.contains(&(c.0 + dx, c.1 + dy)))))
        .map(|c| {
            DVec3::new(
                (c.0 as f64 + 0.5) * CELL_M,
                (c.1 as f64 + 0.5) * CELL_M,
                CELL_M * 0.5,
            )
        })
        .collect();
    let n = centres.len().max(1) as f64;
    let mean = centres.iter().copied().sum::<DVec3>() / n;
    let (mut sxx, mut sxy, mut syy) = (0.0, 0.0, 0.0);
    for c in &centres {
        let d = *c - mean;
        sxx += d.x * d.x;
        sxy += d.x * d.y;
        syy += d.y * d.y;
    }
    let angle = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    let long = DVec3::new(angle.cos(), angle.sin(), 0.0);
    let across = DVec3::new(-long.y, long.x, 0.0);
    let extent = |axis: DVec3| {
        centres
            .iter()
            .map(|c| (*c - mean).dot(axis).abs())
            .fold(0.0, f64::max)
    };
    let nearest = |p: DVec3| {
        centres
            .iter()
            .copied()
            .min_by(|a, b| a.distance(p).total_cmp(&b.distance(p)))
            .unwrap_or(p)
    };
    let (el, ea) = (0.6 * extent(long), 0.7 * extent(across));
    let corners = [
        nearest(mean - long * el),
        nearest(mean + long * el),
        nearest(mean - across * ea),
        nearest(mean + across * ea),
    ];
    (Arc::new(map), corners)
}

/// People who step aside: each recorded track is pushed away from the
/// robot by a social force (Helbing and Molnár 1995: `strength *
/// exp((radii - distance) / range)`, weaker for a robot behind them) and
/// pulled back onto the recording by a critically damped spring, so people
/// still walk where they walked, around the robot.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reaction {
    /// Repulsion at contact (m/s^2).
    pub(crate) strength_mps2: f64,
    /// Its range (m).
    pub(crate) range_m: f64,
    /// Weight of a robot directly behind a person (1 in front).
    pub(crate) behind: f64,
    /// Spring back to the recording (1/s^2).
    pub(crate) spring: f64,
    /// Fastest sidestep (m/s) and farthest (m).
    pub(crate) max_speed_mps: f64,
    pub(crate) max_offset_m: f64,
    /// Looking ahead (s): the push comes from where the robot will be
    /// closest within this time, both keeping their velocities, not from
    /// where it is (0: where it is). [`step_aside`] does not look ahead.
    pub(crate) anticipation_s: f64,
}

impl Default for Reaction {
    fn default() -> Self {
        Self {
            strength_mps2: 2.1,
            range_m: 0.3,
            behind: 0.35,
            spring: 2.0,
            max_speed_mps: 1.0,
            max_offset_m: 1.0,
            anticipation_s: 0.0,
        }
    }
}

/// Where each person is off their recording: (time, offset, its velocity)
/// over time; and where the robot was last step.
#[derive(Default)]
pub(crate) struct Offsets(BTreeMap<i64, Vec<(f64, DVec3, DVec3)>>, Option<DVec3>);

impl Offsets {
    fn at(&self, id: i64, t: f64) -> (DVec3, DVec3) {
        self.0
            .get(&id)
            .and_then(|h| h.iter().rev().find(|e| e.0 <= t + 1e-9))
            .map_or((DVec3::ZERO, DVec3::ZERO), |e| (e.1, e.2))
    }

    /// One step of `dt_s` with the robot at `robot`; returns everyone's
    /// position.
    pub(crate) fn step(
        &mut self,
        run: &Run,
        r: &Reaction,
        robot: DVec3,
        t: f64,
        dt_s: f64,
    ) -> Vec<DVec3> {
        let mut out = Vec::new();
        let robot_vel = self
            .1
            .replace(robot)
            .map_or(DVec3::ZERO, |b| (robot - b) / dt_s.max(1e-9));
        for (id, track) in &run.people {
            let Some(rec) = Run::position(track, t) else {
                continue;
            };
            let (mut off, mut vel) = self.at(*id, t - dt_s);
            let pos = rec + off;
            let motion = Run::position(track, t - FRAME_DT_S).map_or(DVec3::ZERO, |b| rec - b);
            let mut away = (pos - robot).truncate();
            if r.anticipation_s > 0.0 {
                // Closest approach within the look-ahead.
                let rel_v = (motion / FRAME_DT_S + vel - robot_vel).truncate();
                let tc = (-away.dot(rel_v) / rel_v.length_squared().max(1e-9))
                    .clamp(0.0, r.anticipation_s);
                away += rel_v * tc;
            }
            let d = away.length().max(1e-6);
            let n = (away / d).extend(0.0);
            let walking = motion.truncate().normalize_or_zero();
            // Facing the robot: cos = 1; with it behind: -1.
            let cos = if walking == glam::DVec2::ZERO {
                1.0
            } else {
                walking.dot(-away / d)
            };
            let w = r.behind + (1.0 - r.behind) * 0.5 * (1.0 + cos);
            let push =
                r.strength_mps2 * ((ROBOT_RADIUS_M + PED_RADIUS_M - d) / r.range_m).exp() * w;
            let acc = n * push - off * r.spring - vel * 2.0 * r.spring.sqrt();
            vel += acc * dt_s;
            vel = vel.clamp_length_max(r.max_speed_mps);
            off = (off + vel * dt_s).clamp_length_max(r.max_offset_m);
            self.0.entry(*id).or_default().push((t, off, vel));
            out.push(rec + off);
        }
        out
    }
}

/// The forecast of people who will step aside: each mode of each person is
/// pushed off its path by the same social force and spring as
/// [`Offsets::step`], against the robot at `robot(t)` (its last plan), so
/// the robot plans on people making way for it.
pub(crate) fn step_aside(forecast: &mut ForecastSet, r: &Reaction, robot: impl Fn(f64) -> DVec3) {
    const DT_S: f64 = 0.05;
    for agent in &mut forecast.agents {
        for mode in &mut agent.modes {
            let path = mode.clone();
            let (mut off, mut vel) = (DVec3::ZERO, DVec3::ZERO);
            let mut t = mode.states.first().map_or(0.0, |s| s.t_s);
            for k in 0..mode.states.len() {
                let (end, walking) = (mode.states[k].t_s, mode.states[k].velocity_mps);
                while t + 1e-9 < end {
                    let dt = DT_S.min(end - t);
                    t += dt;
                    let at = path.position_at(t).unwrap_or(path.states[k].position_m) + off;
                    let away = (at - robot(t)).truncate();
                    let d = away.length().max(1e-6);
                    let n = (away / d).extend(0.0);
                    let walking = walking.truncate().normalize_or_zero();
                    let cos = if walking == glam::DVec2::ZERO {
                        1.0
                    } else {
                        walking.dot(-away / d)
                    };
                    let w = r.behind + (1.0 - r.behind) * 0.5 * (1.0 + cos);
                    let push = r.strength_mps2
                        * ((ROBOT_RADIUS_M + PED_RADIUS_M - d) / r.range_m).exp()
                        * w;
                    let acc = n * push - off * r.spring - vel * 2.0 * r.spring.sqrt();
                    vel = (vel + acc * dt).clamp_length_max(r.max_speed_mps);
                    off = (off + vel * dt).clamp_length_max(r.max_offset_m);
                }
                mode.states[k].position_m += off;
                mode.states[k].velocity_mps += vel;
            }
        }
    }
}

/// How a navigator plans on people who step aside for it.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Anticipate {
    /// Each person's forecast pushed off its path by the robot's last
    /// plan ([`step_aside`]).
    LastPlan(Reaction),
    /// The planner's search pushes them, branch by branch
    /// (`SpaceTimeAstar::step_aside`).
    Search(Reaction),
}

impl Reaction {
    /// The same reaction as the planner's search takes it (no look-ahead).
    pub(crate) fn for_search(&self) -> StepAside {
        StepAside {
            strength_mps2: self.strength_mps2,
            range_m: self.range_m,
            behind: self.behind,
            spring_per_s2: self.spring,
            max_speed_mps: self.max_speed_mps,
            max_offset_m: self.max_offset_m,
        }
    }
}

/// The robot at one replanning step: where it is, the plan it follows
/// next, and the forecast it planned on.
#[derive(Clone, Debug)]
pub(crate) struct Step {
    pub(crate) t_s: f64,
    pub(crate) at: DVec3,
    pub(crate) plan: Vec<(f64, DVec3)>,
    pub(crate) forecast: ForecastSet,
}

/// One crossing; returns (collided, reached, time, min clearance).
pub(crate) fn episode(
    run: &Run,
    map: &Arc<VoxelGrid>,
    still: bool,
    t0: f64,
    start: DVec3,
    goal: DVec3,
) -> (bool, bool, f64, f64) {
    episode_traced(run, map, still, None, t0, start, goal, &mut Vec::new())
}

/// [`episode`] with people who step aside ([`Reaction`]).
pub(crate) fn episode_reactive(
    run: &Run,
    map: &Arc<VoxelGrid>,
    still: bool,
    reaction: Reaction,
    t0: f64,
    start: DVec3,
    goal: DVec3,
) -> (bool, bool, f64, f64) {
    episode_traced(
        run,
        map,
        still,
        Some(reaction),
        t0,
        start,
        goal,
        &mut Vec::new(),
    )
}

/// [`episode`], people reacting with `reaction` (or as recorded), recording
/// each replanning step in `trace`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn episode_traced(
    run: &Run,
    map: &Arc<VoxelGrid>,
    still: bool,
    reaction: Option<Reaction>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
    trace: &mut Vec<Step>,
) -> (bool, bool, f64, f64) {
    let cv = ConstantVelocityForecaster {
        dt_s: 0.2,
        sigma0_m: 0.05,
        sigma_growth_mps: if still { 0.0 } else { 0.15 },
    };
    episode_with(run, map, &cv, still, reaction, None, t0, start, goal, trace)
}

/// [`episode_traced`] with the cv forecast of people who step aside for the
/// robot's last plan ([`step_aside`]), people reacting with `reaction` or
/// as recorded.
pub(crate) fn episode_anticipating(
    run: &Run,
    map: &Arc<VoxelGrid>,
    reaction: Option<Reaction>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
) -> (bool, bool, f64, f64) {
    let cv = ConstantVelocityForecaster {
        dt_s: 0.2,
        sigma0_m: 0.05,
        sigma_growth_mps: 0.15,
    };
    episode_with(
        run,
        map,
        &cv,
        false,
        reaction,
        Some(Anticipate::LastPlan(Reaction::default())),
        t0,
        start,
        goal,
        &mut Vec::new(),
    )
}

/// One crossing with any forecaster of the people.
#[allow(clippy::too_many_arguments)]
pub(crate) fn episode_with(
    run: &Run,
    map: &Arc<VoxelGrid>,
    forecaster: &dyn Forecaster,
    still: bool,
    reaction: Option<Reaction>,
    anticipate: Option<Anticipate>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
    trace: &mut Vec<Step>,
) -> (bool, bool, f64, f64) {
    let planner = SpaceTimeAstar {
        max_duration_s: 30.0,
        max_expansions: 60_000,
        // With no safe plan, the least risky one (see
        // `SpaceTimeAstar::fallback_risk_weight_s`), not standing still;
        // THOR_LEAST_RISK=0 turns it off.
        fallback_risk_weight_s: env_f("THOR_LEAST_RISK", 50.0),
        step_aside: match anticipate {
            Some(Anticipate::Search(r)) => Some(r.for_search()),
            _ => None,
        },
        ..SpaceTimeAstar::default()
    };
    let (mut p, mut t) = (start, t0);
    let mut min_clear = f64::INFINITY;
    let mut offsets = Offsets::default();
    let mut last: Option<Trajectory3> = None;
    while t < t0 + MAX_EPISODE_S {
        if p.distance(goal) <= 0.4 {
            return (min_clear <= 0.0, true, t - t0, min_clear);
        }
        let mut forecast = forecaster
            .forecast(
                &run.tracks_shifted(t, still, |id, tt| offsets.at(id, tt).0),
                t,
                6.0,
            )
            .expect("forecast");
        if let Some(Anticipate::LastPlan(r)) = &anticipate {
            // THOR_ANTICIPATE=line: people step aside from the straight
            // line to the goal at full speed, not the last plan.
            let line = std::env::var("THOR_ANTICIPATE").is_ok_and(|v| v == "line");
            step_aside(&mut forecast, r, |tt| {
                if line {
                    let to = goal - p;
                    p + to.normalize_or_zero() * (tt - t).max(0.0).min(to.length())
                } else {
                    last.as_ref().and_then(|tr| tr.position_at(tt)).unwrap_or(p)
                }
            });
        }
        // THOR_SLOW_S > 0: no faster than covers the clearance to the
        // nearest person seen in that many seconds (THOR_SLOW_MIN at least);
        // with THOR_SLOW_CROWD = n, only with n people or more within 3 m.
        let mut speed = env_f("THOR_SPEED", 1.0);
        let slow_s = env_f("THOR_SLOW_S", 0.0);
        let seen: Vec<f64> = forecast
            .agents
            .iter()
            .filter_map(|a| a.modes.first()?.states.first())
            .map(|s| s.position_m.truncate().distance(p.truncate()))
            .collect();
        let crowded =
            seen.iter().filter(|d| **d <= 3.0).count() as f64 >= env_f("THOR_SLOW_CROWD", 0.0);
        if slow_s > 0.0 && crowded {
            let clear =
                seen.iter().fold(f64::INFINITY, |m, d| m.min(*d)) - ROBOT_RADIUS_M - PED_RADIUS_M;
            speed = speed.min((clear / slow_s).max(env_f("THOR_SLOW_MIN", 0.3)));
        }
        let problem = NavProblem {
            map: map.clone(),
            forecast: Arc::new(forecast),
            start_m: p,
            start_t_s: t,
            goal_m: goal,
            goal_tolerance_m: 0.4,
            robot_radius_m: ROBOT_RADIUS_M,
            limits: KinematicLimits {
                max_speed_mps: speed,
                max_vertical_speed_mps: 0.0,
            },
            risk_threshold: 0.05,
        };
        let plan = planner.plan(&problem).ok();
        last.clone_from(&plan);
        trace.push(Step {
            t_s: t,
            at: p,
            plan: plan.as_ref().map_or_else(Vec::new, |tr| {
                (0..=30)
                    .filter_map(|k| {
                        let tt = t + 0.2 * f64::from(k);
                        tr.position_at(tt).map(|q| (tt, q))
                    })
                    .collect()
            }),
            forecast: (*problem.forecast).clone(),
        });
        for k in 1..=8 {
            let tt = t + FRAME_DT_S * f64::from(k) / 8.0;
            let q = plan.as_ref().and_then(|tr| tr.position_at(tt)).unwrap_or(p);
            let people = match &reaction {
                Some(r) => offsets.step(run, r, q, tt, FRAME_DT_S / 8.0),
                None => run.present(tt),
            };
            for person in people {
                min_clear = min_clear
                    .min(q.truncate().distance(person.truncate()) - ROBOT_RADIUS_M - PED_RADIUS_M);
            }
        }
        p = plan
            .as_ref()
            .and_then(|tr| tr.position_at(t + FRAME_DT_S))
            .unwrap_or(p);
        t += FRAME_DT_S;
    }
    (min_clear <= 0.0, false, MAX_EPISODE_S, min_clear)
}

/// The Nav2-style navigator (`support/nav2.rs`) on the walked space, for
/// comparison. Returns (collided, reached, time, min clearance).
pub(crate) fn episode_nav2(
    run: &Run,
    free: &HashSet<(i64, i64)>,
    reaction: Option<Reaction>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
) -> (bool, bool, f64, f64) {
    episode_nav2_traced(run, free, reaction, t0, start, goal, &mut Vec::new())
}

/// [`episode_nav2`], recording every control step in `trace`: where the
/// robot goes over it, then its global path, and the people as its costmap
/// has them (standing where they were seen).
pub(crate) fn episode_nav2_traced(
    run: &Run,
    free: &HashSet<(i64, i64)>,
    reaction: Option<Reaction>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
    trace: &mut Vec<Step>,
) -> (bool, bool, f64, f64) {
    use crate::nav2::{drive, Room, RES};
    let (x0, x1) = (
        free.iter().map(|c| c.0).min().unwrap_or(0) - 1,
        free.iter().map(|c| c.0).max().unwrap_or(0) + 1,
    );
    let (y0, y1) = (
        free.iter().map(|c| c.1).min().unwrap_or(0) - 1,
        free.iter().map(|c| c.1).max().unwrap_or(0) + 1,
    );
    let ox = x0 as f64 * CELL_M + 0.5 * RES;
    let oy = y0 as f64 * CELL_M + 0.5 * RES;
    let w = (((x1 - x0 + 1) as f64 * CELL_M) / RES).round() as usize;
    let h = (((y1 - y0 + 1) as f64 * CELL_M) / RES).round() as usize;
    let wall = (0..w * h)
        .map(|k| {
            let (x, y) = (ox + (k % w) as f64 * RES, oy + (k / w) as f64 * RES);
            !free.contains(&((x / CELL_M).floor() as i64, (y / CELL_M).floor() as i64))
        })
        .collect();
    let room = Room { ox, oy, w, h, wall };
    let mut offsets = Offsets::default();
    drive(
        &room,
        ROBOT_RADIUS_M,
        PED_RADIUS_M,
        t0,
        start,
        goal,
        0.4,
        MAX_EPISODE_S,
        run.present(t0),
        &mut |t, q, dt| match &reaction {
            Some(r) => offsets.step(run, r, q, t, dt),
            None => run.present(t),
        },
        &mut |s| {
            let mut plan = vec![(s.t_s, s.at), (s.t_s + 0.1, s.next)];
            let mut d = 0.0;
            let mut last = s.next;
            for pt in s.path {
                d += last.distance(pt);
                last = pt;
                plan.push((s.t_s + 0.1 + d, pt));
            }
            trace.push(Step {
                t_s: s.t_s,
                at: s.at,
                plan,
                forecast: still_people(&s.people, s.t_s),
            });
        },
    )
}

/// People standing where they are, as a forecast (for drawing).
pub(crate) fn still_people(people: &[DVec3], t: f64) -> ForecastSet {
    ForecastSet {
        created_at_s: t,
        horizon_s: 0.0,
        agents: people
            .iter()
            .enumerate()
            .map(|(i, p)| AgentForecast {
                agent_id: i as u64,
                radius_m: PED_RADIUS_M,
                half_height_m: 0.0,
                sigma0_m: 0.0,
                sigma_growth_mps: 0.0,
                modes: vec![TrajectoryMode {
                    probability: 1.0,
                    states: vec![TimedState {
                        t_s: t,
                        position_m: *p,
                        velocity_mps: DVec3::ZERO,
                    }],
                }],
            })
            .collect(),
    }
}

/// The crossings of a run: `per_run` start times with at least four people
/// in the room, spread over the run, alternating between the crossing
/// along the walked space and the one across it, both ways. Each is
/// (index, start time, start, goal).
pub(crate) fn crossings(
    run: &Run,
    corners: &[DVec3; 4],
    per_run: usize,
) -> Vec<(usize, f64, DVec3, DVec3)> {
    let candidates: Vec<f64> = (10..)
        .map(|k| f64::from(k) * FRAME_DT_S)
        .take_while(|t| *t < run.end_s - MAX_EPISODE_S)
        .filter(|t| run.present(*t).len() >= 4)
        .collect();
    let stride = (candidates.len() / per_run).max(1);
    candidates
        .iter()
        .step_by(stride)
        .take(per_run)
        .enumerate()
        .map(|(i, &t0)| {
            let (a, b) = if i % 2 == 0 {
                (corners[0], corners[1])
            } else {
                (corners[2], corners[3])
            };
            let (s, g) = if (i / 2) % 2 == 0 { (a, b) } else { (b, a) };
            (i, t0, s, g)
        })
        .collect()
}

// ---------------------------------------------------------------- goals

pub(crate) fn env_f(key: &str, default: f64) -> f64 {
    std::env::var(key)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// Where people go: THÖR's participants walk between a few goals in the
/// lab. A forecast that knows the goals and the room's free space: each
/// person heads for each goal along the shortest way through the walked
/// space, at their own speed, with a probability from how well their last
/// 3.2 s of walking fits that way; a constant-velocity mode hedges.
#[derive(Debug, Clone)]
pub(crate) struct GoalForecaster {
    /// The goals (m).
    pub(crate) goals: Vec<DVec3>,
    /// Per goal: walking distance from each free cell (m).
    dist: Vec<HashMap<(i64, i64), f64>>,
    /// Sharpness of the goal likelihood.
    pub(crate) kappa: f64,
    /// Weight of the constant-velocity mode.
    pub(crate) cv_weight: f64,
    /// Uncertainty growth (m/s).
    pub(crate) sigma_growth_mps: f64,
    /// How fast a person's velocity turns onto the way to a goal (s).
    pub(crate) tau_s: f64,
    /// Sharpness of the heading-now likelihood.
    pub(crate) kappa_heading: f64,
}

fn cell_of(p: DVec3) -> (i64, i64) {
    ((p.x / CELL_M).floor() as i64, (p.y / CELL_M).floor() as i64)
}

/// The walked space as a floor plan for
/// [`robot_stack::navigation::FloorPlanForecaster`].
pub(crate) fn floor_plan(free: &HashSet<(i64, i64)>) -> robot_stack::navigation::FloorGrid {
    let (x0, x1) = (
        free.iter().map(|c| c.0).min().unwrap_or(0),
        free.iter().map(|c| c.0).max().unwrap_or(0),
    );
    let (y0, y1) = (
        free.iter().map(|c| c.1).min().unwrap_or(0),
        free.iter().map(|c| c.1).max().unwrap_or(0),
    );
    let (nx, ny) = ((x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize);
    let cells = (0..nx * ny)
        .map(|i| free.contains(&(x0 + (i % nx) as i64, y0 + (i / nx) as i64)))
        .collect();
    robot_stack::navigation::FloorGrid::new(
        centre_of((x0, y0)).truncate(),
        CELL_M,
        nx,
        ny,
        cells,
        0.0,
    )
    .expect("floor plan")
}

/// The floor-plan forecaster on the walked space `free`; the weight of
/// its straight way from `FLOOR_STRAIGHT` (default the library's).
pub(crate) fn floor_forecaster(
    free: &HashSet<(i64, i64)>,
) -> robot_stack::navigation::FloorPlanForecaster {
    let mut f = robot_stack::navigation::FloorPlanForecaster::new(vec![floor_plan(free)]);
    f.straight_weight = env_f("FLOOR_STRAIGHT", f.straight_weight);
    f
}

fn centre_of(c: (i64, i64)) -> DVec3 {
    DVec3::new(
        (c.0 as f64 + 0.5) * CELL_M,
        (c.1 as f64 + 0.5) * CELL_M,
        0.0,
    )
}

impl GoalForecaster {
    /// Goals learned from `runs` (other runs than the one forecast): where
    /// people stood still (under 0.15 m/s for 1.2 s or more), merged within
    /// 1.2 m, kept if at least `min_visits` stops were there; distances
    /// through `free`.
    pub(crate) fn learn(runs: &[&Run], free: &HashSet<(i64, i64)>, min_visits: usize) -> Self {
        let mut stops: Vec<DVec3> = Vec::new();
        for r in runs {
            for tr in r.people.values() {
                let mut still: Vec<DVec3> = Vec::new();
                for w in tr.windows(2) {
                    let dt = w[1].0 - w[0].0;
                    let slow =
                        dt > 0.0 && dt < 1.5 * FRAME_DT_S && w[0].1.distance(w[1].1) / dt < 0.15;
                    if slow {
                        still.push(w[1].1);
                    } else {
                        if still.len() >= 3 {
                            stops.push(still.iter().copied().sum::<DVec3>() / still.len() as f64);
                        }
                        still.clear();
                    }
                }
            }
        }
        // Greedy clustering.
        let mut clusters: Vec<(DVec3, usize)> = Vec::new();
        for s in stops {
            match clusters.iter_mut().find(|c| c.0.distance(s) < 1.2) {
                Some(c) => {
                    c.0 = (c.0 * c.1 as f64 + s) / (c.1 + 1) as f64;
                    c.1 += 1;
                }
                None => clusters.push((s, 1)),
            }
        }
        let goals: Vec<DVec3> = clusters
            .into_iter()
            .filter(|c| c.1 >= min_visits)
            .map(|c| c.0)
            .collect();
        let dist = goals.iter().map(|g| walking_distance(free, *g)).collect();
        Self {
            goals,
            dist,
            kappa: env_f("GOAL_KAPPA", 4.0),
            cv_weight: env_f("GOAL_CV", 0.2),
            sigma_growth_mps: 0.1,
            tau_s: env_f("GOAL_TAU", 1.5),
            kappa_heading: env_f("GOAL_KH", 3.0),
        }
    }

    /// From `p` at velocity `v`, `n` steps of `dt` heading for goal `g`:
    /// the velocity turns onto the way to it with time constant `tau_s`,
    /// at `speed`.
    fn steer(&self, g: usize, p: DVec3, v: DVec3, speed: f64, dt: f64, n: usize) -> Vec<DVec3> {
        let (mut q, mut v) = (p, v);
        let mut out = vec![q];
        for _ in 0..n {
            let ahead = self.walk(g, q, 0.8) - q;
            let want = if ahead.truncate().length() > 0.05 {
                ahead.truncate().normalize().extend(0.0) * speed
            } else {
                DVec3::ZERO
            };
            v += (want - v) * (dt / self.tau_s).min(1.0);
            q += v * dt;
            out.push(q);
        }
        out
    }

    fn d(&self, g: usize, p: DVec3) -> Option<f64> {
        self.dist[g].get(&cell_of(p)).copied()
    }

    /// From `p`, `len` metres along the way to goal `g`.
    fn walk(&self, g: usize, mut p: DVec3, mut len: f64) -> DVec3 {
        while len > 1e-6 {
            let Some(here) = self.d(g, p) else {
                return p;
            };
            if here < 0.3 {
                return p;
            }
            let c = cell_of(p);
            let next = (-1..=1)
                .flat_map(|dx| (-1..=1).map(move |dy| (c.0 + dx, c.1 + dy)))
                .filter_map(|n| self.dist[g].get(&n).map(|d| (n, *d)))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let Some((n, dn)) = next else {
                return p;
            };
            let target = if dn < 0.3 {
                self.goals[g]
            } else {
                centre_of(n)
            };
            let step = (target - p).truncate();
            let l = step.length();
            if l < 1e-6 {
                return p;
            }
            let k = l.min(len);
            p += (step / l * k).extend(0.0);
            len -= k;
        }
        p
    }
}

/// Walking distance from every free cell to `goal` (8-connected Dijkstra).
fn walking_distance(free: &HashSet<(i64, i64)>, goal: DVec3) -> HashMap<(i64, i64), f64> {
    let start = free.iter().copied().min_by(|a, b| {
        centre_of(*a)
            .distance(goal)
            .total_cmp(&centre_of(*b).distance(goal))
    });
    let mut dist: HashMap<(i64, i64), f64> = HashMap::new();
    let Some(start) = start else {
        return dist;
    };
    let mut heap = std::collections::BinaryHeap::new();
    dist.insert(start, 0.0);
    heap.push((std::cmp::Reverse(0u64), start));
    while let Some((std::cmp::Reverse(dmm), c)) = heap.pop() {
        let d = dmm as f64 / 1000.0;
        if d > dist.get(&c).copied().unwrap_or(f64::INFINITY) + 1e-9 {
            continue;
        }
        for dx in -1..=1 {
            for dy in -1..=1 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                let n = (c.0 + dx, c.1 + dy);
                if !free.contains(&n) {
                    continue;
                }
                // No corner cutting.
                if dx != 0
                    && dy != 0
                    && !(free.contains(&(c.0 + dx, c.1)) && free.contains(&(c.0, c.1 + dy)))
                {
                    continue;
                }
                let nd = d + CELL_M
                    * if dx != 0 && dy != 0 {
                        std::f64::consts::SQRT_2
                    } else {
                        1.0
                    };
                if nd + 1e-9 < dist.get(&n).copied().unwrap_or(f64::INFINITY) {
                    dist.insert(n, nd);
                    heap.push((std::cmp::Reverse((nd * 1000.0) as u64), n));
                }
            }
        }
    }
    dist
}

impl Forecaster for GoalForecaster {
    fn provenance(&self) -> Provenance {
        Provenance::classical("goal_directed")
    }

    fn forecast(
        &self,
        tracks: &[AgentTrack],
        now_s: f64,
        horizon_s: f64,
    ) -> Result<ForecastSet, ForesightError> {
        let dt = 0.2;
        let n = (horizon_s / dt).round() as usize;
        let mut agents = Vec::with_capacity(tracks.len());
        for track in tracks {
            let h = &track.history;
            let (first, last) = (h[0], h[h.len() - 1]);
            let span = (last.t_s - first.t_s).max(1e-6);
            let walked: f64 = h
                .windows(2)
                .map(|w| w[0].position_m.distance(w[1].position_m))
                .sum();
            let speed = (walked / span).clamp(0.0, 1.8);
            let v = track.velocity_estimate().unwrap_or(DVec3::ZERO);
            let p = last.position_m;
            let roll = |f: &dyn Fn(f64) -> DVec3| -> Vec<TimedState> {
                (0..=n)
                    .map(|k| {
                        let tau = dt * k as f64;
                        TimedState {
                            t_s: now_s + tau,
                            position_m: f(tau),
                            velocity_mps: DVec3::ZERO,
                        }
                    })
                    .collect()
            };
            let mut modes = Vec::new();
            if speed >= 0.3 {
                // Likelihood of each goal: how much of the way walked over
                // the history brought them closer along the way to it.
                let mut w: Vec<(usize, f64)> = (0..self.goals.len())
                    .filter_map(|g| {
                        let (d0, d1) = (self.d(g, first.position_m)?, self.d(g, p)?);
                        if d1 < 1.0 {
                            return None;
                        }
                        let e = ((d0 - d1) / walked.max(1e-6)).clamp(-1.0, 1.0);
                        let way = (self.walk(g, p, 1.0) - p).truncate().normalize_or_zero();
                        let cos = v.truncate().normalize_or_zero().dot(way);
                        Some((
                            g,
                            (self.kappa * (e - 1.0) + self.kappa_heading * (cos - 1.0)).exp(),
                        ))
                    })
                    .collect();
                let total: f64 = w.iter().map(|x| x.1).sum();
                w.sort_by(|a, b| b.1.total_cmp(&a.1));
                for (g, wi) in w.into_iter().take(3) {
                    let prob = (1.0 - self.cv_weight) * wi / total.max(1e-12);
                    if prob < 0.05 {
                        continue;
                    }
                    let path = self.steer(g, p, v, speed, dt, n);
                    modes.push(TrajectoryMode {
                        probability: prob,
                        states: roll(&|tau| path[((tau / dt).round() as usize).min(n)]),
                    });
                }
            }
            let cv_p = if modes.is_empty() {
                1.0
            } else {
                self.cv_weight
            };
            modes.push(TrajectoryMode {
                probability: cv_p,
                states: roll(&|tau| p + v * tau),
            });
            agents.push(AgentForecast {
                agent_id: track.agent_id,
                radius_m: track.radius_m,
                half_height_m: 0.0,
                sigma0_m: 0.05,
                sigma_growth_mps: self.sigma_growth_mps,
                modes,
            });
        }
        Ok(ForecastSet {
            created_at_s: now_s,
            horizon_s,
            agents,
        })
    }
}
