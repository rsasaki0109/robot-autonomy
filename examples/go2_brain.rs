//! The brain of a simulated Unitree Go2 crossing THÖR: what its laser
//! sees in, a plan out, one JSON line each way (`scripts/go2/go2_thor.py` is
//! the body, in MuJoCo).
//!
//! - **In** (stdin), every scan: `{"t": s, "x": m, "y": m, "ranges": [m;
//!   360], "plan": bool}`: where the robot is, and its laser's ranges
//!   (beam k at -pi + 2 pi k / 360 in the world frame, up to 8 m).
//! - **Brain:** the detector and tracker of `support/sense.rs` (a beam is
//!   on a person when it ends 0.2 m short of the known walls; clusters;
//!   `robot-perception`'s `Cartesian3DTracker`), then with `"plan": true`
//!   `bridge::forecast_from_tracks` and `SpaceTimeAstar` with the
//!   least-risk fallback, for a robot of `--radius` (0.35 m: the Go2's
//!   body is 0.7 m long) at up to 1 m/s.
//! - **Out** (stdout): first `{"t0", "start", "goal"}` of the crossing,
//!   then per scan `{"det": [[x, y]], "tracks": [[x, y, vx, vy]], "plan":
//!   [[t, x, y]]}` (`plan` only when asked: 3 s of it every 0.1 s, empty
//!   when there is none).
//!
//! - **Flags:** `--radius M`, `--speed M/S`, `--lead S`; `--response S`
//!   plans for a body that reaches each velocity with that time constant,
//!   from the velocity it has (`"vx"`, `"vy"` in); `--limits F,S,B,T` also
//!   for how fast it goes forward, sideways and backward (m/s) and turns
//!   (rad/s), from its heading (`"yaw"` in).
//!
//! ```bash
//! cargo run --release --example go2_brain --features navigation,perception -- \
//!     data/thor Exp_3_run_3 3
//! ```

#[path = "support/nav2.rs"]
mod nav2;
#[path = "support/sense.rs"]
mod sense;
#[path = "support/thor.rs"]
mod thor;

use std::collections::HashSet;
use std::io::{BufRead, Write};
use std::sync::Arc;

use glam::DVec3;
use robot_stack::bridge::{forecast_from_tracks, TrackForecastConfig};
use robot_stack::navigation::{BodyLimits, KinematicLimits, NavProblem, SpaceTimeAstar};
use sense::{Laser, Senses, Walls};
use thor::{crossings, env_f, free_space, room, Run, CELL_M, PED_RADIUS_M, RUNS};

/// The brain's flags (see the module docs).
struct Options {
    /// Robot radius to plan for (m).
    radius: f64,
    /// Planning speed limit (m/s).
    speed: f64,
    /// Plan from where the body will be this far ahead (s).
    lead: f64,
    /// The body's velocity time constant (s), for the planner to set off
    /// in time (`SpaceTimeAstar::response_s`).
    response: f64,
    /// How fast the body goes forward, sideways, backward (m/s) and turns
    /// (rad/s), for the planner (`SpaceTimeAstar::body_limits`).
    body_limits: Option<BodyLimits>,
}

impl Options {
    fn parse(args: &[String]) -> Self {
        let value = |name: &str| {
            args.iter()
                .position(|a| a == name)
                .and_then(|i| args.get(i + 1))
        };
        let flag =
            |name: &str, default: f64| value(name).and_then(|s| s.parse().ok()).unwrap_or(default);
        Self {
            radius: flag("--radius", 0.35),
            speed: flag("--speed", 1.0),
            lead: flag("--lead", 0.0),
            response: flag("--response", 0.0),
            body_limits: value("--limits").map(|s| {
                let v: Vec<f64> = s
                    .split(',')
                    .map(|x| x.parse().expect("--limits F,S,B,T"))
                    .collect();
                BodyLimits {
                    forward_mps: v[0],
                    sideways_mps: v[1],
                    backward_mps: v[2],
                    turn_rate_rps: v[3],
                }
            }),
        }
    }
}

/// 3 s of the plan every 0.1 s from `t`, as `[t, x, y]`; until the plan
/// starts (`--lead`), the robot keeps going as it goes.
fn sample(
    tr: &robot_stack::navigation::Trajectory3,
    t: f64,
    lead: f64,
    o: DVec3,
    vel: DVec3,
) -> Vec<[f64; 3]> {
    (0..=30)
        .filter_map(|k| {
            let tt = t + 0.1 * f64::from(k);
            let q = if tt < t + lead {
                Some(o + vel * (tt - t))
            } else {
                tr.position_at(tt)
            };
            q.map(|q| [tt, q.x, q.y])
        })
        .collect()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let data = args.get(1).map_or("data/thor", String::as_str);
    let name = args.get(2).map_or("Exp_3_run_3", String::as_str);
    let index: usize = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(3);
    let Options {
        radius,
        speed,
        lead,
        response,
        body_limits,
    } = Options::parse(&args);
    let exp = &name[..5];
    let runs: Vec<(&str, Run)> = RUNS
        .iter()
        .filter(|r| r.starts_with(exp))
        .map(|r| {
            (
                *r,
                Run::load(&std::fs::read_to_string(format!("{data}/{r}.csv")).expect("run csv")),
            )
        })
        .collect();
    let all: Vec<&Run> = runs.iter().map(|(_, r)| r).collect();
    let free = free_space(&all);
    let (map, corners) = room(&free);
    let run = &runs.iter().find(|(n, _)| *n == name).expect("run name").1;
    let (_, t0, start, goal) = crossings(run, &corners, 16)
        .into_iter()
        .find(|c| c.0 == index)
        .expect("crossing index");
    let mut out = std::io::stdout().lock();
    writeln!(
        out,
        "{}",
        serde_json::json!({"t0": t0, "start": [start.x, start.y], "goal": [goal.x, goal.y]})
    )
    .expect("stdout");
    out.flush().expect("flush");

    let laser = Laser {
        fit_m: 0.0,
        fit_gaps: false,
        shins: false,
        find_shins: false,
        sigma_m: 0.1,
        beams: 360,
        range_m: 8.0,
        noise_m: 0.0,
        legs: false,
    };
    // The walls of the room as built (the map, not every cell anyone
    // walked in): the body's walls are the map's.
    let d = map.dims();
    let o = map.origin_m();
    let room_free: HashSet<(i64, i64)> = (0..d[0])
        .flat_map(|x| (0..d[1]).map(move |y| (x, y)))
        .filter(|&(x, y)| !map.is_occupied_cell([x, y, 0]))
        .map(|(x, y)| {
            let c = o + DVec3::new(x as f64 + 0.5, y as f64 + 0.5, 0.0) * CELL_M;
            ((c.x / CELL_M).floor() as i64, (c.y / CELL_M).floor() as i64)
        })
        .collect();
    let walls = Walls(&room_free);
    let mut senses = Senses::with(laser);
    let planner = SpaceTimeAstar {
        max_duration_s: 30.0,
        max_expansions: 60_000,
        fallback_risk_weight_s: env_f("THOR_LEAST_RISK", 50.0),
        response_s: response,
        body_limits,
        ..SpaceTimeAstar::default()
    };
    let config = TrackForecastConfig {
        radius_m: PED_RADIUS_M,
        dt_s: 0.1,
        sigma_growth_mps: 0.15,
        include_tentative: false,
        velocity_sigma_cap_mps: 0.0,
    };
    for line in std::io::stdin().lock().lines() {
        let line = line.expect("stdin");
        let v: serde_json::Value = serde_json::from_str(&line).expect("json line");
        let f = |k: &str| v[k].as_f64().expect("number");
        let (t, o) = (f("t"), DVec3::new(f("x"), f("y"), 0.0));
        let yaw = v["yaw"]
            .as_f64()
            .unwrap_or_else(|| (goal.y - o.y).atan2(goal.x - o.x));
        let vel = DVec3::new(
            v["vx"].as_f64().unwrap_or(0.0),
            v["vy"].as_f64().unwrap_or(0.0),
            0.0,
        );
        let n = laser.beams;
        let wall: Vec<f64> = (0..n)
            .map(|k| {
                let a = -std::f64::consts::PI + 2.0 * std::f64::consts::PI * k as f64 / n as f64;
                let (s, c) = a.sin_cos();
                walls.range(o, c, s, laser.range_m)
            })
            .collect();
        // Against the walls of the beam and its two neighbours: a beam
        // through where two wall boxes touch at a corner stops in the body
        // and not in the grid.
        let ranges: Vec<(f64, f64)> = v["ranges"]
            .as_array()
            .expect("ranges")
            .iter()
            .enumerate()
            .map(|(k, r)| {
                let near = wall[(k + n - 1) % n].min(wall[k]).min(wall[(k + 1) % n]);
                (r.as_f64().unwrap_or(laser.range_m), near)
            })
            .collect();
        senses.observe(o, &ranges, t);
        let mut reply = serde_json::json!({
            "det": senses.detections.iter().map(|d| [d.x, d.y]).collect::<Vec<_>>(),
            "tracks": senses.snapshots.iter().map(|s| [s.position[0], s.position[1], s.velocity[0], s.velocity[1]]).collect::<Vec<_>>(),
        });
        if v["plan"].as_bool().unwrap_or(false) {
            let problem = NavProblem {
                map: Arc::clone(&map),
                forecast: Arc::new(forecast_from_tracks(&senses.snapshots, t, 6.0, &config)),
                // The planner's map is one cell high; plan at its middle, as
                // the crossing's start and goal are.
                start_m: DVec3::new(o.x + vel.x * lead, o.y + vel.y * lead, goal.z),
                start_t_s: t + lead,
                goal_m: goal,
                goal_tolerance_m: 0.4,
                robot_radius_m: radius,
                limits: KinematicLimits {
                    max_speed_mps: speed,
                    max_vertical_speed_mps: 0.0,
                },
                risk_threshold: 0.05,
            };
            let plan = planner
                .plan_from_pose(&problem, vel, yaw)
                .ok()
                .map_or_else(Vec::new, |tr| sample(&tr, t, lead, o, vel));
            reply["plan"] = serde_json::json!(plan);
            if std::env::var_os("GO2_DIAG").is_some() {
                // Whether a plan under the risk threshold exists at all.
                let strict = SpaceTimeAstar {
                    fallback_risk_weight_s: 0.0,
                    ..planner
                };
                reply["safe"] =
                    serde_json::json!(strict.plan_from_pose(&problem, vel, yaw).is_ok());
            }
        }
        writeln!(out, "{reply}").expect("stdout");
        out.flush().expect("flush");
    }
}
