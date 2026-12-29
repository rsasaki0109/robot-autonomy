//! The robot's own senses instead of the motion-capture tracks: a 2D
//! laser on the robot, a detector, the `robot-perception` tracker, and
//! the forecast and plan on what it tracks.
//!
//! - **Laser:** 360 beams, 8 m, at 10 Hz from where the robot is; each beam
//!   stops at the first wall cell (stepped at 0.02 m) or person (a disc of
//!   0.25 m), with 2 cm of range noise. People hide each other and the
//!   walls hide them. `SENSE_BEAMS`, `SENSE_RANGE_M`, `SENSE_NOISE_M`
//!   change it; `SENSE_LEGS=1` puts it at knee height, where a person is
//!   two legs (discs of 0.06 m, 0.2 m apart across the way they walk,
//!   swinging 0.3 m along it at 0.9 strides a second when they walk).
//! - **Detector:** a beam is foreground when it ends at least 0.2 m short
//!   of where the map's walls would stop it (the map is known, as it is to
//!   Nav2). Neighbouring foreground beams whose points are within 0.3 m
//!   are one cluster; a cluster up to 1.2 m wide is one person, at its
//!   points' mean moved 0.2 m further from the robot (the laser sees a
//!   person's near side). Two people walking close are one detection.
//! - **Tracker:** `Cartesian3DTracker` (constant velocity Kalman filter,
//!   lifecycle: tentative, confirmed after two hits, lost after 0.5 s,
//!   deleted after 2 s), fed every scan's detections.
//! - **Forecast:** `bridge::forecast_from_tracks`: every confirmed or
//!   lost track at its estimated velocity, its covariance the initial
//!   uncertainty, growing 0.15 m/s as the `cv` forecast's does.

#![allow(dead_code)]

use std::collections::HashSet;
use std::sync::Arc;

use glam::DVec3;
use nalgebra::{Matrix3, Vector3};
use robot_stack::bridge::{forecast_from_tracks, TrackForecastConfig};
use robot_stack::navigation::{KinematicLimits, NavProblem, SpaceTimeAstar, VoxelGrid};
use robot_stack::perception::{
    Cartesian3DTracker, Cartesian3DTrackerConfig, FrameId, ObservationBatch3D,
    Position3DObservation, SensorId, Timestamp, Track3DSnapshot,
};

use crate::thor::{
    env_f, Offsets, Reaction, Run, Step, CELL_M, FRAME_DT_S, MAX_EPISODE_S, PED_RADIUS_M,
    ROBOT_RADIUS_M,
};

#[path = "legs.rs"]
mod legs;

const STEP_M: f64 = 0.02;
const SCAN_DT_S: f64 = 0.1;
const LEG_RADIUS_M: f64 = 0.06;

/// The laser's settings.
#[derive(Clone, Copy)]
pub(crate) struct Laser {
    pub(crate) beams: usize,
    pub(crate) range_m: f64,
    pub(crate) noise_m: f64,
    /// At knee height: people are legs.
    pub(crate) legs: bool,
    /// With > 0, a person (not legs) is the centre of the circle of this
    /// radius (m) that best fits their cluster's points, instead of the
    /// points' mean pushed a fixed way from the robot.
    pub(crate) fit_m: f64,
    /// With `fit_m`: the circle also keeps out of the beams that went by,
    /// so someone half out from behind a corner is not taken to end there.
    pub(crate) fit_gaps: bool,
    /// The scan is at shin height: legs, in pairs, are people (`legs.rs`).
    pub(crate) shins: bool,
    /// Whether they are is found out from what the laser meets.
    pub(crate) find_shins: bool,
    /// How far off a detection is taken to be (m, standard deviation).
    pub(crate) sigma_m: f64,
}

impl Laser {
    pub(crate) fn from_env() -> Self {
        Self {
            beams: env_f("SENSE_BEAMS", 360.0) as usize,
            range_m: env_f("SENSE_RANGE_M", 8.0),
            noise_m: env_f("SENSE_NOISE_M", 0.02),
            legs: env_f("SENSE_LEGS", 0.0) > 0.0,
            fit_m: env_f("SENSE_FIT_M", 0.0),
            fit_gaps: env_f("SENSE_FIT_GAPS", 0.0) > 0.0,
            shins: env_f("SENSE_SHINS", 0.0) > 0.0,
            find_shins: false,
            sigma_m: env_f("SENSE_SIGMA_M", 0.1),
        }
    }

    fn angle(&self, k: usize) -> f64 {
        -std::f64::consts::PI + 2.0 * std::f64::consts::PI * k as f64 / self.beams as f64
    }
}

/// What the laser hits of one person: their body, or their two legs.
fn bodies(laser: &Laser, p: DVec3, v: DVec3, t: f64) -> Vec<(DVec3, f64)> {
    if !laser.legs {
        return vec![(p, PED_RADIUS_M)];
    }
    let speed = v.truncate().length();
    let h = if speed > 0.2 {
        v.truncate() / speed
    } else {
        glam::DVec2::X
    };
    let n = h.perp();
    let swing = if speed > 0.2 {
        0.15 * (2.0 * std::f64::consts::PI * 0.9 * t).sin()
    } else {
        0.0
    };
    [1.0, -1.0]
        .iter()
        .map(|side| {
            let q = p.truncate() + n * 0.1 * side + h * swing * side;
            (q.extend(0.0), LEG_RADIUS_M)
        })
        .collect()
}

/// The walked space as walls for the laser.
pub(crate) struct Walls<'a>(pub(crate) &'a HashSet<(i64, i64)>);

impl Walls<'_> {
    fn wall(&self, x: f64, y: f64) -> bool {
        !self
            .0
            .contains(&((x / CELL_M).floor() as i64, (y / CELL_M).floor() as i64))
    }

    /// How far a beam from `o` along `(c, s)` goes before a wall.
    pub(crate) fn range(&self, o: DVec3, c: f64, s: f64, max_m: f64) -> f64 {
        let mut r = 0.0;
        while r < max_m {
            if self.wall(o.x + c * r, o.y + s * r) {
                return r;
            }
            r += STEP_M;
        }
        max_m
    }
}

/// A small deterministic noise source (same scan, same noise).
fn noise(seed: u64) -> f64 {
    let mut z = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    // Sum of uniforms, roughly normal with unit variance.
    let u = |k: u32| ((z >> (16 * k)) & 0xFFFF) as f64 / 65535.0;
    (u(0) + u(1) + u(2) + u(3) - 2.0) * 3f64.sqrt()
}

/// One scan from `o` at time `t` of people at `people` walking at `vel`:
/// per beam, (range, range the walls alone would give).
pub(crate) fn scan(
    laser: &Laser,
    walls: &Walls,
    o: DVec3,
    people: &[DVec3],
    vel: &[DVec3],
    t: f64,
) -> Vec<(f64, f64)> {
    let discs: Vec<(DVec3, f64)> = people
        .iter()
        .zip(vel)
        .flat_map(|(p, v)| bodies(laser, *p, *v, t))
        .collect();
    (0..laser.beams)
        .map(|k| {
            let (s, c) = laser.angle(k).sin_cos();
            let wall = walls.range(o, c, s, laser.range_m);
            let mut r = wall;
            for (p, rad) in &discs {
                // Ray-disc: |o + r d - p| = rad.
                let (dx, dy) = (p.x - o.x, p.y - o.y);
                let b = dx * c + dy * s;
                let disc = b * b - (dx * dx + dy * dy - rad * rad);
                if disc >= 0.0 {
                    let hit = b - disc.sqrt();
                    if hit > 0.05 && hit < r {
                        r = hit;
                    }
                }
            }
            let seed = ((t * 1000.0).round() as u64) << 12 | k as u64;
            (
                (r + laser.noise_m * noise(seed)).clamp(0.0, laser.range_m),
                wall,
            )
        })
        .collect()
}

/// The foreground of a scan from `o` (nearer than the walls), in clusters no
/// wider than a person.
fn foreground(laser: &Laser, o: DVec3, ranges: &[(f64, f64)]) -> Vec<Vec<DVec3>> {
    let beams = laser.beams;
    let point = |k: usize, r: f64| {
        let a = laser.angle(k);
        DVec3::new(o.x + r * a.cos(), o.y + r * a.sin(), 0.0)
    };
    let fg: Vec<Option<DVec3>> = ranges
        .iter()
        .enumerate()
        .map(|(k, &(r, wall))| (r < wall - 0.2 && r < laser.range_m - 0.1).then(|| point(k, r)))
        .collect();
    // Start after a background beam so a cluster is not split at -pi.
    let Some(first_bg) = fg.iter().position(Option::is_none) else {
        return Vec::new();
    };
    let mut clusters: Vec<Vec<DVec3>> = Vec::new();
    let mut current: Vec<DVec3> = Vec::new();
    for i in 0..beams {
        let k = (first_bg + i) % beams;
        match fg[k] {
            Some(p) if current.last().is_some_and(|q| q.distance(p) < 0.3) => current.push(p),
            Some(p) => {
                if !current.is_empty() {
                    clusters.push(std::mem::take(&mut current));
                }
                current.push(p);
            }
            None => {
                if !current.is_empty() {
                    clusters.push(std::mem::take(&mut current));
                }
            }
        }
    }
    if !current.is_empty() {
        clusters.push(current);
    }
    clusters.retain(|c| c[0].distance(*c.last().expect("non-empty")) <= 1.2);
    clusters
}

/// People in one scan: clusters of foreground beams.
/// A cluster up to 1.2 m wide is a person, at its points' mean moved
/// further from the robot by about how far a body's (0.2 m) or a leg's
/// (0.05 m) near side is in front of its middle.
/// Each with how far off it is taken to be (m, standard deviation).
pub(crate) fn detect(laser: &Laser, o: DVec3, ranges: &[(f64, f64)]) -> Vec<(DVec3, f64)> {
    detect_in(laser, foreground(laser, o, ranges), o, ranges)
}

/// The same, from the scan's `clusters`.
fn detect_in(
    laser: &Laser,
    clusters: Vec<Vec<DVec3>>,
    o: DVec3,
    ranges: &[(f64, f64)],
) -> Vec<(DVec3, f64)> {
    let push = if laser.legs { 0.05 } else { 0.2 };
    if laser.shins {
        return legs::people(laser, &clusters, o, ranges);
    }
    clusters
        .into_iter()
        .map(|c| {
            let mean = c.iter().copied().sum::<DVec3>() / c.len() as f64;
            let away = (mean - o).truncate().normalize_or_zero().extend(0.0);
            let centre = if laser.fit_m > 0.0 && !laser.legs {
                let start = mean + away * laser.fit_m;
                if laser.fit_gaps {
                    fit_gaps(laser, laser.fit_m, &c, start, o, ranges)
                } else {
                    fit_circle(&c, start, laser.fit_m, o)
                }
            } else {
                mean + away * push
            };
            (centre, laser.sigma_m)
        })
        .collect()
}

/// The centre of the circle of `radius` through `points` in the least
/// squares sense, from `start` (each step moves it to the mean of where
/// each point says the centre is: `radius` from it, the way the centre
/// lies now). Kept on the far side of the points from the robot at `o`:
/// the laser sees a body's near side.
fn fit_circle(points: &[DVec3], start: DVec3, radius: f64, o: DVec3) -> DVec3 {
    let mean = points.iter().copied().sum::<DVec3>() / points.len() as f64;
    let mut c = start;
    for _ in 0..10 {
        let next = points
            .iter()
            .map(|p| *p + (c - *p).normalize_or_zero() * radius)
            .sum::<DVec3>()
            / points.len() as f64;
        if next.distance(c) < 1e-4 {
            c = next;
            break;
        }
        c = next;
    }
    let ray = (mean - o).truncate();
    let beyond = (c - mean).truncate().dot(ray.normalize_or_zero());
    // A fit that comes nearer than the points, or more than a radius
    // beyond them, is no fit (too few points or too straight a cluster).
    if (0.0..=radius).contains(&beyond) {
        c
    } else {
        start
    }
}

/// The centre of the circle of `radius` through `points` that keeps out
/// of the beams that went further than it (Gauss-Newton from `start`, which
/// it is held to loosely, for the few points of a narrow cluster leave the
/// side open). A beam stopped nearer, by a corner, says nothing.
pub(crate) fn fit_gaps(
    laser: &Laser,
    radius: f64,
    points: &[DVec3],
    start: DVec3,
    o: DVec3,
    ranges: &[(f64, f64)],
) -> DVec3 {
    const POINT_M: f64 = 0.02;
    const HELD_M: f64 = 0.15;
    let mut c = start;
    for _ in 0..15 {
        // The normal equations of the pull to `start`, the points and the
        // beams the circle is in the way of.
        let w0 = (POINT_M / HELD_M).powi(2);
        let (mut xx, mut xy, mut yy) = (w0, 0.0, w0);
        let mut to = (c - start).truncate() * w0;
        let mut add = |from: DVec3| {
            let d = (c - from).truncate();
            let (n, off) = (d.normalize_or_zero(), d.length() - radius);
            xx += n.x * n.x;
            xy += n.x * n.y;
            yy += n.y * n.y;
            to += n * off;
        };
        points.iter().for_each(|p| add(*p));
        for (k, &(range, _)) in ranges.iter().enumerate() {
            let a = laser.angle(k);
            let u = DVec3::new(a.cos(), a.sin(), 0.0);
            let along = u.dot(c - o);
            let nearest = o + u * along;
            if along > 0.0 && range > along && nearest.distance(c) < radius {
                add(nearest);
            }
        }
        let det = xx * yy - xy * xy;
        let step = glam::DVec2::new(yy * to.x - xy * to.y, xx * to.y - xy * to.x) / det;
        c -= step.clamp_length_max(0.1).extend(0.0);
        if step.length() < 1e-4 {
            break;
        }
    }
    if c.distance(start) < 1.5 * radius {
        c
    } else {
        start
    }
}

/// Each person's velocity from their nearest place `dt_s` before.
pub(crate) fn velocities(people: &[DVec3], before: &[DVec3], dt_s: f64) -> Vec<DVec3> {
    people
        .iter()
        .map(|p| {
            before
                .iter()
                .min_by(|a, b| a.distance(*p).total_cmp(&b.distance(*p)))
                .filter(|q| q.distance(*p) < 0.3)
                .map_or(DVec3::ZERO, |q| (*p - *q) / dt_s)
        })
        .collect()
}

/// Where one scan's beams hit, and whether each is foreground (for
/// drawing).
pub(crate) fn hits(
    laser: &Laser,
    walls: &Walls,
    o: DVec3,
    people: &[DVec3],
    vel: &[DVec3],
    t: f64,
) -> Vec<(DVec3, bool)> {
    scan(laser, walls, o, people, vel, t)
        .into_iter()
        .enumerate()
        .filter(|(_, (r, _))| *r < laser.range_m - 0.1)
        .map(|(k, (r, wall))| {
            let a = laser.angle(k);
            (
                DVec3::new(o.x + r * a.cos(), o.y + r * a.sin(), 0.0),
                r < wall - 0.2,
            )
        })
        .collect()
}

/// The laser, detector and tracker of one crossing.
pub(crate) struct Senses {
    kind: legs::Kind,
    laser: Laser,
    tracker: Cartesian3DTracker,
    /// The people of the last scan, to know which way they walk (legs).
    last: Vec<DVec3>,
    sequence: u64,
    pub(crate) snapshots: Vec<Track3DSnapshot>,
    /// Detections of the last scan (for drawing).
    pub(crate) detections: Vec<DVec3>,
    /// Against the recorded people within 5 m: (people, of them detected
    /// within 0.5 m, detections, of them false, summed position error of the
    /// detected).
    pub(crate) stats: (usize, usize, usize, usize, f64),
}

impl Senses {
    pub(crate) fn new() -> Self {
        Self::with(Laser::from_env())
    }

    pub(crate) fn with(laser: Laser) -> Self {
        Self::with_tracker(laser, Cartesian3DTrackerConfig::default())
    }

    pub(crate) fn with_tracker(laser: Laser, config: Cartesian3DTrackerConfig) -> Self {
        Self {
            laser,
            kind: legs::Kind::default(),
            last: Vec::new(),
            tracker: Cartesian3DTracker::new(config).expect("tracker"),
            sequence: 0,
            snapshots: Vec::new(),
            detections: Vec::new(),
            stats: (0, 0, 0, 0, 0.0),
        }
    }

    /// One scan at `t` from `o`, through the detector into the tracker.
    pub(crate) fn sense(&mut self, walls: &Walls, o: DVec3, people: &[DVec3], t: f64) {
        let vel = velocities(people, &self.last, SCAN_DT_S);
        self.last = people.to_vec();
        let laser = self.laser;
        self.observe(o, &scan(&laser, walls, o, people, &vel, t), t);
        for p in people.iter().filter(|p| p.distance(o) <= 5.0) {
            self.stats.0 += 1;
            if let Some(e) = self
                .detections
                .iter()
                .map(|d| d.distance(*p))
                .filter(|e| *e < 0.5)
                .reduce(f64::min)
            {
                self.stats.1 += 1;
                self.stats.4 += e;
            }
        }
        self.stats.2 += self.detections.len();
        self.stats.3 += self
            .detections
            .iter()
            .filter(|d| people.iter().all(|p| p.distance(**d) >= 0.5))
            .count();
    }

    /// One scan's (range, walls-only range) per beam, from `o` at `t`,
    /// through the detector into the tracker.
    pub(crate) fn observe(&mut self, o: DVec3, ranges: &[(f64, f64)], t: f64) {
        let clusters = foreground(&self.laser, o, ranges);
        if self.laser.find_shins {
            self.laser.shins = self.kind.told(&self.laser, &clusters, o, ranges);
        }
        let found = detect_in(&self.laser, clusters, o, ranges);
        self.track_each(found, t);
    }

    /// People found some other way at `t`, into the tracker.
    pub(crate) fn track(&mut self, detections: Vec<DVec3>, t: f64) {
        let sigma = self.laser.sigma_m;
        self.track_each(detections.into_iter().map(|d| (d, sigma)).collect(), t);
    }

    /// The same, each with how far off it is taken to be (m).
    fn track_each(&mut self, found: Vec<(DVec3, f64)>, t: f64) {
        self.detections = found.iter().map(|f| f.0).collect();
        let batch = ObservationBatch3D {
            sensor_id: SensorId::new(0),
            sequence: self.sequence,
            timestamp: Timestamp::from_nanos((t * 1e9).round() as i64),
            frame_id: FrameId::new("world"),
            observations: found
                .iter()
                .map(|(d, sigma)| Position3DObservation {
                    position: Vector3::new(d.x, d.y, 0.0),
                    covariance: Matrix3::from_diagonal(&Vector3::new(
                        sigma * sigma,
                        sigma * sigma,
                        1e-4,
                    )),
                    class_label: None,
                    appearance: None,
                    score: Some(0.9),
                    velocity: None,
                })
                .collect(),
        };
        self.sequence += 1;
        self.snapshots = self.tracker.process_batch(&batch).expect("tracker batch");
    }
}

/// One crossing planned on what the robot's own laser tracks. Returns
/// (collided, reached, time, min clearance), scored against the recorded
/// people as everywhere else.
#[allow(clippy::too_many_arguments)]
pub(crate) fn episode_sensed(
    run: &Run,
    map: &Arc<VoxelGrid>,
    free: &HashSet<(i64, i64)>,
    reaction: Option<Reaction>,
    t0: f64,
    start: DVec3,
    goal: DVec3,
    trace: &mut Vec<Step>,
) -> (bool, bool, f64, f64) {
    let planner = SpaceTimeAstar {
        max_duration_s: 30.0,
        max_expansions: 60_000,
        fallback_risk_weight_s: env_f("THOR_LEAST_RISK", 50.0),
        ..SpaceTimeAstar::default()
    };
    let config = TrackForecastConfig {
        radius_m: PED_RADIUS_M,
        dt_s: 0.1,
        sigma_growth_mps: 0.15,
        include_tentative: false,
        velocity_sigma_cap_mps: 0.0,
    };
    let walls = Walls(free);
    let mut senses = Senses::new();
    let (mut p, mut t) = (start, t0);
    let mut min_clear = f64::INFINITY;
    let mut offsets = Offsets::default();
    let people_at = |offsets: &mut Offsets, q: DVec3, tt: f64, dt: f64| match &reaction {
        Some(r) => offsets.step(run, r, q, tt, dt),
        None => run.present(tt),
    };
    // The robot has been looking for 1 s before it sets off.
    for k in (1..=10).rev() {
        let tt = t0 - SCAN_DT_S * f64::from(k);
        senses.sense(&walls, p, &run.present(tt), tt);
    }
    let mut people = run.present(t);
    senses.sense(&walls, p, &people, t);
    while t < t0 + MAX_EPISODE_S {
        if p.distance(goal) <= 0.4 {
            report(&senses);
            return (min_clear <= 0.0, true, t - t0, min_clear);
        }
        let forecast = forecast_from_tracks(&senses.snapshots, t, 6.0, &config);
        let problem = NavProblem {
            map: map.clone(),
            forecast: Arc::new(forecast),
            start_m: p,
            start_t_s: t,
            goal_m: goal,
            goal_tolerance_m: 0.4,
            robot_radius_m: ROBOT_RADIUS_M,
            limits: KinematicLimits {
                max_speed_mps: env_f("THOR_SPEED", 1.0),
                max_vertical_speed_mps: 0.0,
            },
            risk_threshold: 0.05,
        };
        let plan = planner.plan(&problem).ok();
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
            people = people_at(&mut offsets, q, tt, FRAME_DT_S / 8.0);
            for person in &people {
                min_clear = min_clear
                    .min(q.truncate().distance(person.truncate()) - ROBOT_RADIUS_M - PED_RADIUS_M);
            }
            if k % 2 == 0 {
                senses.sense(&walls, q, &people, tt);
            }
        }
        p = plan
            .as_ref()
            .and_then(|tr| tr.position_at(t + FRAME_DT_S))
            .unwrap_or(p);
        t += FRAME_DT_S;
    }
    report(&senses);
    (min_clear <= 0.0, false, MAX_EPISODE_S, min_clear)
}

/// With `SENSE_STATS` set, one line per crossing on stderr: how well the
/// detector saw the recorded people.
fn report(senses: &Senses) {
    if std::env::var_os("SENSE_STATS").is_some() {
        let s = senses.stats;
        eprintln!("SENSE {} {} {} {} {:.4}", s.0, s.1, s.2, s.3, s.4);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_circle_fit_finds_a_body_seen_from_the_side() {
        // A 0.2 m body at (2, 1), seen from the origin: the laser's hits on
        // its near side, 1 degree apart.
        let (c, r) = (DVec3::new(2.0, 1.0, 0.0), 0.2);
        let mut points = Vec::new();
        for k in -40..=40 {
            let a = (c.y.atan2(c.x)) + f64::from(k).to_radians();
            let u = DVec3::new(a.cos(), a.sin(), 0.0);
            // The nearer crossing of the ray with the circle.
            let b = u.dot(c);
            let disc = b * b - (c.length_squared() - r * r);
            if disc >= 0.0 {
                points.push(u * (b - disc.sqrt()));
            }
        }
        let mean = points.iter().copied().sum::<DVec3>() / points.len() as f64;
        let away = mean.normalize();
        let fit = fit_circle(&points, mean + away * r, r, DVec3::ZERO);
        assert!(fit.distance(c) < 0.01, "fit {fit}");
        // The points' mean pushed 0.2 m from the robot is 0.046 m off.
        let old = (mean + away * 0.2).distance(c);
        assert!(old > 0.04, "{old}");
    }

    #[test]
    fn a_body_half_out_from_behind_a_corner_is_where_it_is() {
        // A 0.2 m body at (2, 0), its lower part behind a corner 1 m away.
        let laser = Laser {
            beams: 360,
            range_m: 8.0,
            noise_m: 0.0,
            legs: false,
            fit_m: 0.2,
            fit_gaps: true,
            shins: false,
            find_shins: false,
            sigma_m: 0.05,
        };
        let c = DVec3::new(2.0, 0.0, 0.0);
        let ranges: Vec<(f64, f64)> = (0..laser.beams)
            .map(|k| {
                let a = laser.angle(k);
                if (-0.5..0.05).contains(&a) {
                    return (1.0, 1.0);
                }
                let disc = 0.04 - (2.0 * a.sin()).powi(2);
                if disc > 0.0 && a.cos() > 0.0 {
                    (2.0 * a.cos() - disc.sqrt(), 6.0)
                } else {
                    (6.0, 6.0)
                }
            })
            .collect();
        let off = |laser: &Laser| {
            let found = detect(laser, DVec3::ZERO, &ranges);
            assert_eq!(found.len(), 1);
            found[0].0.distance(c)
        };
        let (gaps, plain) = (
            off(&laser),
            off(&Laser {
                fit_gaps: false,
                ..laser
            }),
        );
        assert!(gaps < 0.03, "{gaps}");
        assert!(plain > 0.08, "{plain}");
    }
}
