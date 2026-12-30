//! Up the stairs to a loft among people, on the robot's own laser: the
//! scene `scripts/ros2/stairs_nav2.py` drives the real Nav2 through (the
//! live demo's "Stairs to a loft"), with the same laser, for this stack's
//! detector, tracker, forecast and ground planner.
//!
//! - **Laser:** as Nav2's there: 360 beams, 8 m, 10 Hz, 0.3 m over the
//!   ground under the robot, tilting with the slope it stands on, so that
//!   from the floor it sees the stairs as a wall and no one up on the loft;
//!   here with 2 cm of noise on top.
//! - **Known:** the building (the ground's height and the walls, as a map)
//!   and where the robot is and how it tilts. Not the people: a beam that
//!   ends 0.2 m short of where the building would stop it is one
//!   (`support/sense.rs`), tracked by `robot-perception`.
//! - **Plan:** every 0.3 s, 0.1 s late, `TerrainSpaceTimeAstar::plan_on`
//!   among the tracks' forecasts, kept to the ground (`forecast_on_ground`).
//!   The base walks it as it is, sideways too, at up to 1 m/s.
//!
//! Going slower toward the places on its way that the laser cannot see into
//! (0.35 m/s from 1 m before) touched someone as often: they come down the
//! stairs unseen till they are at the lowest step.
//!
//! `look` in place of `laser` leans the body up to 22 degrees toward its way
//! (a legged robot can) to see along the stairs before it is on them, by as
//! much as shows the most of the next 5 m; the laser then sees the floor
//! close behind. It takes 0.3 s, and what it takes its tilt to be is 0.5
//! degrees off, scan by scan. And when no way is safe, it looks for one again
//! with people's forecasts spreading by 0.1 m/s, not 0.2, before it settles
//! for the least risky (`STAIRS_NARROW`, 0: off).
//!
//! ```bash
//! cargo run --release --example stairs_laser --features navigation,perception -- \
//!     look out.jsonl 20       # or laser, or told: people's places and speeds given
//! ```
//!
//! Then `[seconds]`: people that much further on their ways (0), and
//! `[dir]`: keep each run's way there. Start k has them 1.7 k s further on.

#![allow(clippy::too_many_lines)]

#[path = "support/nav2.rs"]
#[allow(dead_code)]
mod nav2;
#[path = "support/sense.rs"]
mod sense;
#[path = "support/thor.rs"]
mod thor;

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use glam::{DVec2, DVec3};
use robot_stack::bridge::{forecast_from_tracks, TrackForecastConfig};
use robot_stack::foresight::{AgentForecast, ForecastSet, TimedState, TrajectoryMode};
use robot_stack::navigation::{
    forecast_on_ground, HeightField, TerrainSpaceTimeAstar, TerrainVehicle, TimedTerrainPath,
    TimedTerrainProblem,
};
use robot_stack::perception::Cartesian3DTrackerConfig;
use sense::{Laser, Senses};

const W: f64 = 14.0;
const H: f64 = 8.0;
const CELL: f64 = 0.1;
const LOFT: f64 = 1.0;
const RADIUS: f64 = 0.3;
const TALL: f64 = 0.5;
const LASER_M: f64 = 0.3;
const PERSON_R: f64 = 0.25;
const PERSON_TALL: f64 = 1.7;
const START: DVec2 = DVec2::new(1.1, 1.5);
const GOAL: DVec2 = DVec2::new(12.5, 6.9);
const MAX_S: f64 = 90.0;
const APART_S: f64 = 1.7;
/// The most the body leans to look (22 degrees), how fast (rad/s, about),
/// and how far along its way it wants to see (m).
const LEAN: f64 = 0.4;
const LEAN_RATE: f64 = 1.2;
const LOOK_M: f64 = 5.0;
/// How far off the robot's sense of its tilt is, a scan (0.5 degrees).
const TILT_SIGMA: f64 = 0.009;
/// Frames a second, as the demo's; a scan every 3, a plan every 9.
const FPS: f64 = 30.0;
/// From, to, m/s, how far along at the demo's start.
const PEOPLE: [(DVec2, DVec2, f64, f64); 4] = [
    (DVec2::new(12.6, 5.7), DVec2::new(4.2, 5.7), 0.8, 0.15),
    (DVec2::new(3.4, 7.2), DVec2::new(3.4, 0.8), 0.9, 0.3),
    (DVec2::new(12.8, 1.0), DVec2::new(7.2, 3.6), 0.9, 0.5),
    (DVec2::new(13.2, 5.2), DVec2::new(10.2, 7.4), 0.6, 0.2),
];

/// The floor's height, the steps as the slope they are walked as.
fn ground(p: DVec2) -> f64 {
    if p.x >= 9.0 && p.y >= 4.4 {
        LOFT
    } else if (6.5..9.0).contains(&p.x) && (5.0..6.4).contains(&p.y) {
        (p.x - 6.5) / 2.5 * LOFT
    } else {
        0.0
    }
}

/// The top of what stands in each 0.1 m cell; `None` outside the room.
struct Tops(Vec<f64>);

impl Tops {
    const NX: usize = 140;
    const NY: usize = 80;

    fn new() -> Self {
        let mut top = vec![0.0; Self::NX * Self::NY];
        let mut place = |x0: f64, y0: f64, x1: f64, y1: f64, z: f64| {
            let c = |v: f64| (v / CELL).round() as usize;
            for j in c(y0)..c(y1) {
                top[j * Self::NX + c(x0)..j * Self::NX + c(x1)].fill(z);
            }
        };
        place(9.0, 4.5, W, H, LOFT);
        for k in 0..5 {
            let k = f64::from(k);
            place(6.5 + 0.5 * k, 5.0, 7.0 + 0.5 * k, 6.4, 0.2 * (k + 1.0));
        }
        place(9.0, 4.4, W, 4.5, LOFT + 1.0);
        place(9.0, 4.5, 9.1, 5.0, LOFT + 1.0);
        place(9.0, 6.4, 9.1, H, LOFT + 1.0);
        place(0.0, 0.0, W, 0.1, 2.6);
        place(0.0, H - 0.1, W, H, 2.6);
        place(0.0, 0.0, 0.1, H, 2.6);
        place(W - 0.1, 0.0, W, H, 2.6);
        Self(top)
    }

    fn at(&self, p: DVec2) -> Option<f64> {
        let (i, j) = ((p.x / CELL).floor(), (p.y / CELL).floor());
        (i >= 0.0 && j >= 0.0 && i < Self::NX as f64 && j < Self::NY as f64)
            .then(|| self.0[j as usize * Self::NX + i as usize])
    }

    /// Whether the robot, `room` larger than it is, can be at `p`: nothing
    /// in its body, no edge under it.
    fn stands(&self, p: DVec2, room: f64) -> bool {
        let g = ground(p);
        let (mut lo, mut hi) = (g, g);
        let n = (RADIUS / CELL).ceil() as i64 + 1;
        let (ci, cj) = ((p.x / CELL).floor(), (p.y / CELL).floor());
        for dj in -n..=n {
            for di in -n..=n {
                let c = DVec2::new(ci + di as f64 + 0.5, cj + dj as f64 + 0.5) * CELL;
                if c.distance(p) > RADIUS + room {
                    continue;
                }
                let Some(top) = self.at(c) else { return false };
                let q = ground(c);
                (lo, hi) = (lo.min(q), hi.max(q));
                if top > q + 0.25 && top > g + 0.05 {
                    return false;
                }
            }
        }
        hi - lo <= 0.35
    }
}

/// Everyone's place and velocity at each frame for `s` seconds.
fn ways(s: f64) -> Vec<Vec<(DVec2, DVec2)>> {
    let mut along = PEOPLE.map(|p| p.3);
    let (mut way, mut wait) = ([1.0; 4], [0.0; 4]);
    let mut out: Vec<Vec<(DVec2, DVec2)>> = Vec::new();
    for _ in 0..(s * FPS) as usize {
        out.push(
            PEOPLE
                .iter()
                .enumerate()
                .map(|(i, &(a, b, v, _))| {
                    let go = if wait[i] > 0.0 { 0.0 } else { way[i] * v };
                    (a.lerp(b, along[i]), (b - a).normalize() * go)
                })
                .collect(),
        );
        for (i, &(a, b, v, _)) in PEOPLE.iter().enumerate() {
            if wait[i] > 0.0 {
                wait[i] -= 1.0 / FPS;
                continue;
            }
            along[i] += way[i] * v / FPS / a.distance(b);
            if along[i] <= 0.0 || along[i] >= 1.0 {
                along[i] = along[i].clamp(0.0, 1.0);
                way[i] = -way[i];
                wait[i] = 0.8;
            }
        }
    }
    out
}

/// From the robot to a person, m, below 0 touching; far on another level.
fn gap(at: DVec2, p: DVec2) -> f64 {
    let (rz, pz) = (ground(at), ground(p));
    if pz > rz + TALL + 0.05 || rz > pz + PERSON_TALL {
        return f64::INFINITY;
    }
    at.distance(p) - RADIUS - PERSON_R
}

/// Uniform noise made normal (Box-Muller), from a counter.
fn noise(n: u64) -> f64 {
    let u = |k: u64| {
        let mut z = (2 * n + k).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    (-2.0 * (1.0 - u(0)).ln()).sqrt() * (2.0 * PI * u(1)).cos()
}

/// The slope along x the robot stands on, over the length of its body.
fn slope(at: DVec2) -> DVec2 {
    let half = DVec2::new(0.3, 0.0);
    let s = (ground(at + half) - ground(at - half)) / 0.6;
    DVec2::new(if s.abs() < 0.5 { s } else { 0.0 }, 0.0)
}

/// How far the laser at `at`, its plane rising by `tilt` (m a metre, along x
/// and y), sees along `d` before the building or the floor; and where along
/// it the first of `people` is.
fn beam(
    tops: &Tops,
    at: DVec2,
    tilt: DVec2,
    d: DVec2,
    people: &[DVec2],
    range_m: f64,
) -> (f64, Option<f64>) {
    let (mut r, mut hit) = (0.02, None);
    while r < range_m {
        let q = at + d * r;
        let z = ground(at) + LASER_M + tilt.dot(d) * r;
        if z <= 0.0 || tops.at(q).is_none_or(|top| top > z) {
            break;
        }
        let body =
            |p: &DVec2| p.distance(q) < PERSON_R && z > ground(*p) && z < ground(*p) + PERSON_TALL;
        if hit.is_none() && people.iter().any(body) {
            hit = Some(r);
        }
        r += 0.02;
    }
    (r.min(range_m), hit)
}

/// One scan from `at`: per beam (range, where the building alone stops it).
/// Its plane is `off` from the `tilt` the robot takes it to have; with
/// `margin` above 0, the building is where the nearest of planes that much
/// steeper and flatter has it.
fn scan(
    laser: &Laser,
    tops: &Tops,
    at: DVec2,
    (tilt, off, margin): (DVec2, DVec2, f64),
    people: &[DVec2],
    seed: u64,
) -> Vec<(f64, f64)> {
    (0..laser.beams)
        .map(|k| {
            let d = DVec2::from_angle(-PI + 2.0 * PI * k as f64 / laser.beams as f64);
            let (end, hit) = beam(tops, at, tilt + off, d, people, laser.range_m);
            let mut wall = if off == DVec2::ZERO {
                end
            } else {
                beam(tops, at, tilt, d, &[], laser.range_m).0
            };
            if margin > 0.0 {
                for m in [-margin, margin] {
                    wall = wall.min(beam(tops, at, tilt + d * m, d, &[], laser.range_m).0);
                }
            }
            let seen = hit.unwrap_or(end);
            let seen = if seen < laser.range_m {
                seen + laser.noise_m * noise(seed * laser.beams as u64 + k as u64)
            } else {
                seen
            };
            (seen.clamp(0.0, laser.range_m), wall)
        })
        .collect()
}

/// How far to lean (m a metre, up to [`LEAN`]) to see the most of the next
/// `LOOK_M` of `plan` from `t` on: whether someone stands there. Zero when
/// the level laser sees as much.
fn lean(tops: &Tops, plan: &TimedTerrainPath, t: f64, at: DVec2) -> DVec2 {
    let (mut ahead, mut gone, mut last, mut s) = (Vec::new(), 0.0, at, t);
    while s <= plan.end_t_s() && gone <= LOOK_M {
        let Some(q) = plan.position_at(s).map(DVec3::truncate) else {
            break;
        };
        gone += q.distance(last);
        last = q;
        if q.distance(at) > RADIUS + PERSON_R {
            ahead.push(q);
        }
        s += 0.2;
    }
    let sees = |tilt: DVec2| {
        ahead
            .iter()
            .filter(|q| {
                let to = **q - at;
                let z = ground(at) + LASER_M + tilt.dot(to) - ground(**q);
                let near = to.length() - PERSON_R;
                (0.0..PERSON_TALL).contains(&z)
                    && beam(tops, at, tilt, to.normalize(), &[], near).0 >= near
            })
            .count()
    };
    let stands = slope(at);
    let toward = (last - at).normalize_or_zero();
    let mut best = (sees(stands), DVec2::ZERO);
    for k in 1..=4 {
        let by = toward * LEAN * f64::from(k) / 4.0;
        let n = sees(stands + by);
        if n > best.0 {
            best = (n, by);
        }
    }
    best.1
}

/// The building as the planner has it: the ground for people, and for the
/// robot (10 m high where it cannot stand).
struct Building {
    tops: Tops,
    walked: HeightField,
    field: Arc<HeightField>,
}

impl Building {
    fn new() -> Self {
        let tops = Tops::new();
        let at = DVec2::splat(0.1);
        let field = HeightField::from_fn(at, 0.2, 70, 40, |p| {
            if tops.stands(p, CELL / 2.0) {
                ground(p)
            } else {
                10.0
            }
        });
        let walked = HeightField::from_fn(DVec2::splat(0.05), 0.1, 140, 80, ground);
        Self {
            walked: walked.expect("ground"),
            field: Arc::new(field.expect("field")),
            tops,
        }
    }
}

/// People as upright bodies on the ground, from `agents` at any height, as
/// the planner asks for them: it takes the robot's centre to be on the
/// ground, so that they are its radius lower.
fn standing(building: &Building, mut set: ForecastSet) -> ForecastSet {
    for a in &mut set.agents {
        a.half_height_m = PERSON_TALL / 2.0 - PERSON_R;
        for s in a.modes.iter_mut().flat_map(|m| &mut m.states) {
            s.position_m.z = ground(s.position_m.truncate()) + PERSON_TALL / 2.0;
            s.velocity_mps.z = 0.0;
        }
        for m in &mut a.modes {
            m.states.truncate(1);
        }
    }
    let mut set = forecast_on_ground(&set, &building.walked, 0.25);
    for s in set
        .agents
        .iter_mut()
        .flat_map(|a| &mut a.modes)
        .flat_map(|m| &mut m.states)
    {
        s.position_m.z -= RADIUS;
    }
    set
}

/// How one run went.
#[derive(Default)]
struct Outcome {
    there: bool,
    time_s: f64,
    contacts: usize,
    closest_m: f64,
    /// Frames at which the robot was where it cannot stand.
    bumps: usize,
    /// People within 5 m whom nothing hides, over the scans, and of them
    /// those with a detection within 0.5 m; detections, and those of no one.
    seen: [usize; 4],
    trace: String,
}

/// How the robot knows of people.
#[derive(Clone, Copy, PartialEq)]
enum Knows {
    Told,
    Laser,
    Look,
}

fn run(
    building: &Building,
    people: &[Vec<(DVec2, DVec2)>],
    knows: Knows,
    seed: u64,
    keep: bool,
) -> Outcome {
    let told = knows == Knows::Told;
    let laser = Laser {
        beams: 360,
        range_m: 8.0,
        noise_m: 0.02,
        legs: false,
        fit_m: PERSON_R,
        fit_gaps: false,
        shins: false,
        find_shins: false,
        sigma_m: 0.1,
    };
    let planner = TerrainSpaceTimeAstar {
        wait_s: 0.5,
        time_bucket_s: 0.25,
        heuristic_weight: 1.2,
        max_expansions: 120_000,
        fallback_risk_weight_s: 50.0,
        true_distance: false,
    };
    let config = TrackForecastConfig {
        radius_m: PERSON_R,
        dt_s: 0.25,
        sigma_growth_mps: 0.2,
        ..TrackForecastConfig::default()
    };
    let mut senses = Senses::with_tracker(laser, Cartesian3DTrackerConfig::default());
    let mut out = Outcome {
        closest_m: f64::INFINITY,
        ..Outcome::default()
    };
    let mut plan = TimedTerrainPath::default();
    let mut next: Option<TimedTerrainPath> = None;
    let mut at = START;
    let mut touching = false;
    // How fast people's forecasts spread when looking again for a safe way.
    let narrow = std::env::var("STAIRS_NARROW")
        .map_or(if knows == Knows::Look { 0.1 } else { 0.0 }, |v| {
            v.parse().expect("m/s")
        });
    let mut view = String::new();
    let (mut leaning, mut leans) = (DVec2::ZERO, DVec2::ZERO);
    let warm = FPS as usize; // it has looked round for 1 s
    let frames = warm + (MAX_S * FPS) as usize;
    for (n, now) in people.iter().enumerate().take(frames) {
        let t = n as f64 / FPS;
        if next.as_ref().is_some_and(|p| t >= p.times_s[0]) {
            plan = next.take().unwrap_or_default();
        }
        if let Some(q) = plan.position_at(t) {
            at = q.truncate();
        }
        leaning += (leans - leaning).clamp_length_max(LEAN_RATE / FPS);
        if !told && n.is_multiple_of(3) {
            let places: Vec<DVec2> = now.iter().map(|p| p.0).collect();
            let (off, margin) = if knows == Knows::Look {
                let e = |k: u64| TILT_SIGMA * noise(seed + (k << 40) + n as u64);
                (DVec2::new(e(1), e(2)), 3.0 * TILT_SIGMA)
            } else {
                (DVec2::ZERO, 0.0)
            };
            let tilt = (slope(at) + leaning, off, margin);
            let ranges = scan(&laser, &building.tops, at, tilt, &places, seed + n as u64);
            if keep {
                // Where each beam ends, and whether on a person.
                view.clear();
                for (k, (r, wall)) in ranges.iter().enumerate() {
                    let d = DVec2::from_angle(-PI + 2.0 * PI * k as f64 / ranges.len() as f64);
                    let q = at + d * *r;
                    let z = ground(at) + LASER_M + (tilt.0 + off).dot(d) * r;
                    let _ = write!(
                        view,
                        "{}{:.2},{:.2},{z:.2},{}",
                        if k == 0 { "" } else { "," },
                        q.x,
                        q.y,
                        u8::from(*r < wall - 0.2)
                    );
                }
            }
            senses.observe(at.extend(0.0), &ranges, t);
            let near = |d: &DVec3, p: &DVec2| d.truncate().distance(*p) < 0.5;
            for p in &places {
                let a = (*p - at).to_angle();
                let k = ((a + PI) / (2.0 * PI) * 360.0).round() as usize % 360;
                if p.distance(at) < 5.0 && ranges[k].1 > p.distance(at) {
                    out.seen[0] += 1;
                    out.seen[1] += usize::from(senses.detections.iter().any(|d| near(d, p)));
                }
            }
            out.seen[2] += senses.detections.len();
            out.seen[3] += senses
                .detections
                .iter()
                .filter(|d| !places.iter().any(|p| near(d, p)))
                .count();
        }
        if n < warm {
            continue;
        }
        let since = (n - warm) as f64 / FPS;
        let near = now
            .iter()
            .map(|p| gap(at, p.0))
            .fold(f64::INFINITY, f64::min);
        out.closest_m = out.closest_m.min(near);
        out.contacts += usize::from(near < 0.0 && !touching);
        touching = near < 0.0;
        out.bumps += usize::from(!building.tops.stands(at, 0.0));
        out.time_s = since;
        if (n - warm).is_multiple_of(3) {
            let tracks: Vec<String> = senses
                .snapshots
                .iter()
                .map(|s| format!("[{:.2},{:.2}]", s.position[0], s.position[1]))
                .collect();
            let ahead = plan
                .position_at(t + 0.2)
                .map_or(DVec2::ZERO, |q| q.truncate() - at);
            let _ = write!(
                out.trace,
                "{}[{since:.3},{:.3},{:.3},{:.3},[{}],{:.3},[{view}]]",
                if out.trace.is_empty() { "" } else { "," },
                at.x,
                at.y,
                if leaning.length() > 0.02 {
                    leaning.to_angle()
                } else if ahead.length() > 0.02 {
                    ahead.to_angle()
                } else {
                    0.0
                },
                tracks.join(","),
                leaning.length()
            );
        }
        if at.distance(GOAL) <= 0.2 {
            out.there = true;
            break;
        }
        if (n - warm).is_multiple_of(9) {
            if knows == Knows::Look {
                leans = lean(&building.tops, &plan, t, at);
            }
            // From where it will be once the plan is there.
            let tq = t + 0.15;
            let from = plan.position_at(tq).unwrap_or(at.extend(ground(at)));
            let forecast = if told {
                ForecastSet {
                    created_at_s: tq,
                    horizon_s: 20.0,
                    agents: now
                        .iter()
                        .enumerate()
                        .map(|(i, (p, v))| AgentForecast {
                            agent_id: i as u64,
                            radius_m: PERSON_R,
                            half_height_m: 0.0,
                            sigma0_m: 0.05,
                            sigma_growth_mps: 0.2,
                            modes: vec![TrajectoryMode {
                                probability: 1.0,
                                states: vec![TimedState {
                                    t_s: tq,
                                    position_m: (*p + *v * 0.15).extend(0.0),
                                    velocity_mps: v.extend(0.0),
                                }],
                            }],
                        })
                        .collect(),
                }
            } else {
                forecast_from_tracks(&senses.snapshots, tq, 20.0, &config)
            };
            let problem = TimedTerrainProblem {
                field: building.field.clone(),
                forecast: Arc::new(standing(building, forecast)),
                start_m: from.truncate(),
                start_t_s: tq,
                goal_m: GOAL,
                vehicle: TerrainVehicle {
                    max_climb_rad: 35f64.to_radians(),
                    max_descent_rad: 35f64.to_radians(),
                    flat_speed_mps: 1.0,
                    grade_decay: 1.0,
                    ..TerrainVehicle::legged()
                },
                robot_radius_m: RADIUS,
                risk_threshold: 0.05,
                max_duration_s: 40.0,
            };
            let mut kept = TimedTerrainPath::default();
            if !plan.points.is_empty() {
                kept.points.push(from);
                kept.times_s.push(tq);
                for (p, &s) in plan.points.iter().zip(&plan.times_s).filter(|q| *q.1 > tq) {
                    kept.points.push(*p);
                    kept.times_s.push(s);
                }
            }
            // With no safe way, look for one on a narrower forecast before
            // settling for the least risky.
            let mut problem = problem;
            let strict = TerrainSpaceTimeAstar {
                fallback_risk_weight_s: 0.0,
                ..planner
            };
            if narrow > 0.0 && strict.plan(&problem).is_err() {
                let mut people = (*problem.forecast).clone();
                for a in &mut people.agents {
                    a.sigma0_m = a.sigma0_m.min(0.1);
                    a.sigma_growth_mps = narrow;
                }
                problem.forecast = Arc::new(people);
            }
            next = Some(
                planner
                    .plan_on(&problem, kept, 50.0, 1.0)
                    .unwrap_or_else(|_| TimedTerrainPath {
                        points: vec![from],
                        times_s: vec![tq],
                    }),
            );
        }
    }
    out
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let arg = |k: usize| args.get(k).map(String::as_str);
    let number = |k: usize, or: f64| arg(k).map_or(or, |a| a.parse().expect("a number"));
    let knows = match arg(0) {
        Some("told") => Knows::Told,
        Some("laser") => Knows::Laser,
        Some("look") => Knows::Look,
        _ => panic!("stairs_laser laser|look|told OUT.jsonl [starts [seconds [dir]]]"),
    };
    let (out, starts, later) = (
        arg(1).expect("OUT.jsonl"),
        number(2, 20.0) as usize,
        number(3, 0.0),
    );
    let building = Building::new();
    let ways = ways(later + APART_S * starts as f64 + MAX_S + 5.0);
    let next = AtomicUsize::new(0);
    let lines = Mutex::new(vec![String::new(); starts]);
    std::thread::scope(|s| {
        for _ in 0..std::thread::available_parallelism().map_or(1, usize::from) {
            s.spawn(|| loop {
                let k = next.fetch_add(1, Ordering::Relaxed);
                if k >= starts {
                    break;
                }
                // People walk 1 s while the robot looks round, so that at
                // its start they are where they are for the others.
                let from = ((later + APART_S * k as f64) * FPS).round() as usize;
                let before = FPS as usize;
                let mut people: Vec<_> = Vec::new();
                people.extend((0..before).map(|n| ways[(from + n).saturating_sub(before)].clone()));
                people.extend_from_slice(&ways[from..from + ((MAX_S + 2.0) * FPS) as usize]);
                let r = run(&building, &people, knows, (k as u64) << 20, arg(4).is_some());
                let line = format!(
                    "\"start\": {k}, \"there\": {}, \"time_s\": {:.1}, \"contacts\": {}, \"closest_m\": {:.3}, \"bumps\": {}, \"seen\": {:?}",
                    r.there, r.time_s, r.contacts, r.closest_m, r.bumps, r.seen
                );
                if let Some(dir) = arg(4) {
                    let path = format!("{dir}/{}.{k}.json", args[0]);
                    std::fs::write(path, format!("{{{line}, \"trace\": [{}]}}", r.trace)).expect("trace");
                }
                lines.lock().expect("lines")[k] = format!("{{{line}}}\n");
            });
        }
    });
    let lines = lines.into_inner().expect("lines");
    std::fs::write(out, lines.concat()).expect("write");
}
