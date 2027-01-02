//! A navigation brain for any robot with a 2D laser, map and odometry,
//! one JSON line each way: what `scripts/ros2/brain_node.py` puts between
//! it and ROS 2 (`/map`, `/scan`, TF, `NavigateToPose` in; `/cmd_vel`
//! out).
//!
//! - **In** (stdin), in any order:
//!   - `{"map": {"resolution": m, "origin": [x, y], "width": n, "height":
//!     n, "data": [0..100 or -1]}}`: an occupancy grid as ROS has it (row
//!     by row from the origin; 50 and over is a wall, unknown (-1) free
//!     unless `--unknown-is-wall`, as Nav2 plans through unknown space); or,
//!     in place of `data`, `"runs": [[value, count], ...]`, the same
//!     cells as runs of equal ones: a large map's `data` takes 30 times
//!     its size to read;
//!   - `{"goal": [x, y]}` or `[x, y, heading]` (rad; with a footprint
//!     the plan ends where the outline can turn to it), or `null` to stop;
//!   - per scan: `{"t": s, "x": m, "y": m, "yaw": rad, "vx": m/s, "vy":
//!     m/s, "angle_min": rad, "angle_increment": rad, "range_max": m,
//!     "ranges": [m or null], "plan": bool}`: where the robot is in the
//!     map frame, how fast it goes, and its laser in its own frame, with
//!     `"laser": [x, y, yaw]` where that sits on the robot (else in its
//!     middle, looking ahead); or,
//!     for a 3D lidar, `"points": [[x, y, z]]` in place of the laser
//!     fields: the cloud's points in a height band, in the robot's frame
//!     (see `detect_points`; z may be left out). `"people": [[x, y, vx,
//!     vy]]` (map frame) plans around these people instead of the
//!     brain's own tracks, e.g. a dataset's reference tracks.
//!     `"max_speed": m/s` lowers the speed (and the `--limits`) for this
//!     frame's plan, e.g. in a speed zone. `"path_to": [x, y]` (and
//!     `"path_from": [x, y]`, else from the robot) asks for a path on its
//!     own, whatever the goal: all of it comes back in `"path"`
//!     (`[[t, x, y]]`, empty with `path_error` when there is none), with
//!     `path_ms`.
//! - **Brain:** the scan is resampled to 360 beams in the map frame;
//!   beams that end 0.2 m short of the map's walls are people, clustered
//!   and tracked (`support/sense.rs`, `robot-perception`'s
//!   `Cartesian3DTracker`); with `"plan": true` and a goal, a forecast of
//!   the tracks (`bridge::forecast_from_tracks`) and `SpaceTimeAstar`
//!   around where people will be, with the least-risk fallback.
//! - **Out** (stdout), one line per scan: `{"tracks": [[x, y, vx, vy]],
//!   (the confirmed and lost tracks the forecast is made of)
//!   "plan": [[t, x, y]]}` (`plan` only when asked: 3 s of it every 0.1 s,
//!   empty when there is none (with `--ground`, 4 s out of the way of who
//!   would walk into it there), with why in `plan_error`, and how long
//!   the planner took in `plan_ms`, and `plan_risk`: the highest collision
//!   probability along those 3 s on its own forecast; with a footprint,
//!   `facing`: the heading the outline was checked at for each point, so
//!   the follower can go forward or back as the plan does).
//! - **Stairs:** with `--ground FILE`, the height of the ground, it climbs
//!   (`support/climb.rs`); it plans round people there with `--radius`,
//!   `--speed` and `--restart`, and none of the other flags for how to.
//! - **The ground's height:** `--survey FILE` writes that file from `points`
//!   while the robot is driven round by hand (`support/survey.rs`); with
//!   `"lean": [ahead, left]`, how its body slopes (m a metre), better;
//!   `--lidar X,Y,Z` (0,0,0.1) is where the lidar is on the body.
//! - **Its place:** with either and `--place`, `x`, `y`, `yaw` need only be
//!   where the odometry carried it from the last: it finds its place by the
//!   walls (`support/place.rs`), and says where, `"at": [x, y, yaw]`. With
//!   `--ground`, `"lost": true` when that is not what it sees there: it has
//!   no plan to its goal then, but looks for itself all over the map
//!   (`support/lost.rs`), and plans to where it can tell (`support/seek.rs`);
//!   `"may_be"` lists where it may be, `[x, y, heading]`, `"at"` first.
//! - **Holes:** with `--ground` and `points`, `"drops": [[x, y]]` are the
//!   places where the map has floor and the lidar sees under it
//!   (`support/drops.rs`). It keeps off them till it sees floor there, and if
//!   its plan went over one the reply has another `plan` without being asked.
//! - **Flags:** `--radius M` (0.35), `--speed M/S` (1), `--response S`
//!   (the body's velocity time constant), `--limits F,S,B,T` (forward,
//!   sideways, backward m/s and turn rad/s from its heading; `1,0,0,1.5`
//!   for a differential drive), `--unknown-is-wall`, `--cell M` (0.4: the
//!   map is planned on in cells of about M, a whole number of its own;
//!   on THÖR a SLAM map planned at 0.2 m collided twice as often),
//!   `--max-person-speed M/S` (off: tracks faster than this are forecast
//!   standing still; 1.5 on real lidar in crowds, see
//!   `scripts/crowdbot_perception.py`), and the tracker's `--gate M` (off:
//!   a track and a detection farther apart are never paired), `--accel A`
//!   (1: how fast people's velocity may change, m²/s³) and `--confirm N`
//!   (2 detections make a track), the point detector's `--person-points N`
//!   (10: points in a person), `--person-height M` (0.6: from their lowest
//!   point to their highest) and `--split` (a group too wide for one
//!   person, people standing close, is joined again at half the distance,
//!   down to `--split-link M`, 0.075; on CrowdBot with `--person-points
//!   20` it finds a third to twice as many people at the same precision), and
//!   the planner's `--expansions N` (60000: cells it may expand before it
//!   gives up), `--hard-expansions N` (off: as many for the search
//!   that rejects risk, before the least-risk one) and `--plan-budget-ms
//!   MS` (off: the longest a plan may take; out of time or expansions it
//!   answers with the plan as far as it got toward the goal, with
//!   `"plan_partial": true`, instead of none); `--wall-margin M` (0: a
//!   return within M of the map's walls is the wall, not a person, and so
//!   is a track centred within M of them: pillars' edges are not people
//!   when the localisation or the scan's timing is off a little);
//!   `--clearance M` (0: room the plan keeps from the map's walls beyond
//!   `--radius` where it can, as Nav2's inflation does; a move nearer
//!   costs `--clearance-weight W`, 1, times its time, scaled by the room
//!   missing); `--fallback-max-risk P` (1: off; the least-risk fallback
//!   may move away from people but never into a collision probability
//!   over P, so with someone in the only way it plans none and the robot
//!   stops, instead of planning through them); `--lost-s S` (2: how long a track not seen any more, as
//!   behind someone or something, stays a person at its last velocity);
//!   `--velocity-sigma M/S` (0: off; a track whose velocity the tracker is
//!   unsure of, as one just seen again from behind a pillar, is forecast
//!   to spread as fast as that uncertainty, up to M/S); `--sigma-growth
//!   M/S` (0.15: how fast every forecast's position error grows);
//!   `--person-radius M` (0.25: a tracked person's size to the planner,
//!   with room for being late on the plan); `--flow-cost W` (0: off; where
//!   tracked people have walked costs up to W more per second to be in,
//!   so the robot does not wait or go along there: `support/flow.rs`);
//!   `--commit` (a new plan that sets off the other way from the last
//!   one is taken only once the last has got riskier than it, or the
//!   robot has left it: `support/commit.rs`); `--lead-s L` (0: off; a
//!   walking person also stands where they will be L/2 and L s later, so
//!   a plan crosses their way only with L s to spare, or waits short of
//!   it: `support/lead.rs`); `--blind-lanes` (with `--blind-speed`:
//!   someone hidden is assumed only where tracked people have been seen
//!   walking, learnt as for `--flow-cost`);
//!   `--blind-speed M/S`
//!   (0: off; someone may be where the laser cannot see: at each edge of
//!   what is hidden within `--blind-range M`, 3, deep enough to hide a
//!   person, someone is there with probability `--blind-p P`, 0.5, walking
//!   out at M/S in any direction the map leaves open for `--blind-run M`,
//!   0.4; `support/blind.rs`); `--blind-slow` (instead, or as well:
//!   slow down near the hidden ahead, 0.35 m/s within 1 m of it, 0.35
//!   m/s more each metre on; the reply's `blind_cap`); `--give-way M` (0: off; people stand while
//!   the robot's last plan has it within M m in front of them, and walk on
//!   after: `support/give_way.rs`); `--learn-give-way` (without
//!   `--give-way`: its M learnt from how close in front of tracked people
//!   the robot was when they stood, 0 until they have: `support/yielding.rs`;
//!   each reply has the M used as `"give_way_m"`; `--give-way-memory FILE`
//!   keeps what was seen from one run to the next); `--give-way-search`
//!   (with either: the planner's search knows people stand for it, branch
//!   by branch, instead of standing for its last plan; robot_navigation's
//!   `SpaceTimeAstar::give_way_m`); `--step-aside [A,R,B,K,V,O]` (off;
//!   the planner's search knows people step aside for it, branch by
//!   branch, and back to their way after: A m/s² of push where they touch
//!   the robot facing it, falling by e over R m, B of it from behind, a
//!   spring of K/s² back, at most V m/s and O m off their way; without
//!   values `8,0.3,0.35,2,1,2`, as CrowdBot's market crowds were fitted;
//!   robot_navigation's `SpaceTimeAstar::step_aside`); `--turn-at-walls` (people's forecasts
//!   turn where a wall is within `--turn-m`, 0.55 m, ahead of them: to a side
//!   people have been seen walking, else back: `support/turn.rs`;
//!   `--turn-spread M`, 0: as likely M sooner or M later, since nobody knows
//!   just where someone turns);
//!   `--learn-ways N` (0: off; a track's first N scans it is forecast the ways
//!   people have been seen walking there: `support/ways.rs`);
//!   `--remember S` (0: off; someone who walked out of sight walks on there,
//!   turning before walls, for up to S s: `support/memory.rs`);
//!   `--restart S` (0: off; who has slowed down or stopped within S s may set
//!   off again: on, back or to a side, as likely as staying:
//!   `support/restart.rs`);
//!   `--horizon S` (6: how far ahead people are forecast; the planner looks
//!   further, and after S they walk straight on, through walls too, so with
//!   `--turn-at-walls` waiting for them to be gone looks good, again and
//!   again); `--fit-radius
//!   M` (0: off; a person on a scan is the centre of the circle of radius
//!   M best through their points, not their mean pushed 0.2 m from the
//!   robot: `support/sense.rs`); `--fit-gaps` (with it: the circle also keeps
//!   out of the beams that went by, so someone half out from behind a corner
//!   is where they are, and as quick); `--shins` (the laser is at shin
//!   height: a person is two legs: `support/legs.rs`), `--find-shins` (whether
//!   it is, it finds out from what it meets); `--det-sigma M` (0.1: how far off the tracker
//!   takes a detection to be; less has a new track's velocity right sooner); `--footprint '[[x, y], ...]'` (Nav2's
//!   `footprint`: the robot's outline in its own frame, checked at each
//!   move's heading; a `{"footprint": [[x, y], ...]}` line changes it while
//!   running, `[]` goes back to round `--radius`). On real lidar in a crowd `--gate 0.5
//!   --accel 0.3 --confirm 3` keeps tracks from jumping between people.
//!
//! ```bash
//! cargo build --release --example nav_brain --features navigation,perception
//! ```

#[path = "support/blind.rs"]
mod blind;
#[path = "support/climb.rs"]
mod climb;
#[path = "support/commit.rs"]
mod commit;
#[path = "support/drops.rs"]
mod drops;
#[path = "support/flow.rs"]
mod flow;
#[path = "support/give_way.rs"]
mod give_way;
#[path = "support/lead.rs"]
mod lead;
#[path = "support/lost.rs"]
mod lost;
#[path = "support/memory.rs"]
mod memory;
#[path = "support/nav2.rs"]
mod nav2;
#[path = "support/place.rs"]
mod place;
#[path = "support/restart.rs"]
mod restart;
#[path = "support/seek.rs"]
mod seek;
#[path = "support/sense.rs"]
mod sense;
#[path = "support/survey.rs"]
mod survey;
#[path = "support/thor.rs"]
mod thor;
#[path = "support/turn.rs"]
mod turn;
#[path = "support/ways.rs"]
mod ways;
#[path = "support/yielding.rs"]
mod yielding;

use std::io::{BufRead, Write};
use std::sync::Arc;

use blind::{blind_cap, hidden_people, openings, Blind};
use give_way::give_way;
use glam::DVec3;
use robot_stack::bridge::{forecast_from_tracks, TrackForecastConfig};
use robot_stack::foresight::{
    AgentForecast, ForecastSet, TimedState, TrajectoryMode, WorldForecast,
};
use robot_stack::navigation::{
    BodyLimits, CostField, Footprint, KinematicLimits, NavProblem, SpaceTimeAstar, StepAside,
    Trajectory3, VoxelGrid,
};
use robot_stack::perception::{Cartesian3DTrackerConfig, Track3DSnapshot, TrackLifecycleState};
use sense::{Laser, Senses};
use thor::PED_RADIUS_M;

const BEAMS: usize = 360;
/// A start or goal in a walled-off planning cell moves to the nearest free
/// one within this (m).
const SNAP_M: f64 = 1.0;

/// The map's cells in order, from its `runs` or else its `data`.
fn map_cells(m: &serde_json::Value) -> Box<dyn Iterator<Item = i64> + '_> {
    let value = |v: &serde_json::Value| v.as_i64().unwrap_or(-1);
    if let Some(runs) = m["runs"].as_array() {
        return Box::new(runs.iter().flat_map(move |r| {
            std::iter::repeat_n(value(&r[0]), r[1].as_u64().expect("run length") as usize)
        }));
    }
    Box::new(m["data"].as_array().expect("map data").iter().map(value))
}

/// The map's own cells: where they start, their size, how many in a row, and
/// which are walls.
struct Fine {
    origin: DVec3,
    res: f64,
    width: usize,
    wall: Vec<bool>,
}

impl Fine {
    fn is_wall(&self, i: i64, j: i64) -> bool {
        i >= 0
            && j >= 0
            && (i as usize) < self.width
            && self
                .wall
                .get(j as usize * self.width + i as usize)
                .is_some_and(|w| *w)
    }
}

/// The map: walls for the planner and for telling people from walls.
struct Map {
    grid: Arc<VoxelGrid>,
    /// The height (m) the planner plans at: the middle of its one layer.
    z: f64,
    /// The walls at the map's own resolution, for telling points on them
    /// from points on people.
    fine: Fine,
    /// How near a map wall (m) a return is the wall, not a person
    /// (`--wall-margin`; 0: within a cell of the map's own).
    margin: f64,
    /// The grid's cells known to be free (row-major): any of the map's
    /// own cells in it free, none unknown-as-wall or occupied.
    known_free: Vec<bool>,
}

impl Map {
    /// The grid in cells of about `cell_m` (a whole number of the map's
    /// cells; a cell is a wall when any map cell in it is): the planner
    /// searches cells, and a SLAM map's 0.05 m ones are many.
    fn from_json(m: &serde_json::Value, unknown_is_wall: bool, cell_m: f64) -> Self {
        let f = |k: &str| m[k].as_f64().expect("map number");
        let (w, h) = (f("width") as usize, f("height") as usize);
        let res = f("resolution");
        let k = ((cell_m / res).round() as usize).max(1);
        let origin = DVec3::new(
            m["origin"][0].as_f64().expect("origin"),
            m["origin"][1].as_f64().expect("origin"),
            0.0,
        );
        let mut grid = VoxelGrid::new(origin, res * k as f64, [w.div_ceil(k), h.div_ceil(k), 1])
            .expect("map geometry");
        let mut wall = vec![false; w * h];
        let gw = w.div_ceil(k);
        let mut known_free = vec![false; gw * h.div_ceil(k)];
        for (i, v) in map_cells(m).enumerate() {
            if (0..50).contains(&v) {
                known_free[i / w / k * gw + i % w / k] = true;
            }
            if v >= 50 || (v < 0 && unknown_is_wall) {
                grid.set_occupied_cell([i % w / k, i / w / k, 0], true);
            }
            if v >= 50 {
                wall[i] = true;
            }
        }
        Self {
            grid: Arc::new(grid),
            z: res * k as f64 * 0.5,
            fine: Fine {
                origin,
                res,
                width: w,
                wall,
            },
            margin: 0.0,
            known_free,
        }
    }

    /// Whether `p` is on a wall: within a cell of one at the map's own
    /// resolution, or within `margin` of one's centre. A margin keeps the
    /// edges of round things (pillars, posts) from being people when the
    /// localisation is a few centimetres off.
    fn on_wall(&self, p: DVec3) -> bool {
        self.near_wall(p, self.margin)
    }

    /// Whether `p` is within a cell of a wall at the map's own resolution,
    /// or within `margin` of one's centre.
    fn near_wall(&self, p: DVec3, margin: f64) -> bool {
        let (origin, res) = (self.fine.origin, self.fine.res);
        let (i, j) = (
            ((p.x - origin.x) / res).floor() as i64,
            ((p.y - origin.y) / res).floor() as i64,
        );
        let n = ((margin / res).ceil() as i64).max(1);
        (-n..=n).any(|di| {
            (-n..=n).any(|dj| {
                let near =
                    di.abs() <= 1 && dj.abs() <= 1 || (di as f64).hypot(dj as f64) * res <= margin;
                near && self.fine.is_wall(i + di, j + dj)
            })
        })
    }

    /// Whether a wall is within `reach` (m) of `p` the way `v` goes.
    fn wall_ahead(&self, p: DVec3, v: DVec3, reach: f64) -> bool {
        let step = v.normalize_or_zero() * self.fine.res;
        let n = (reach / self.fine.res).ceil() as usize;
        (1..=n).any(|k| self.near_wall(p + step * k as f64, 0.0))
    }

    /// The tracks, without those centred on the walls when there is a
    /// margin: a person's centre is a body's half-width from any wall.
    fn off_walls(&self, tracks: &[Track3DSnapshot]) -> Vec<Track3DSnapshot> {
        tracks
            .iter()
            .filter(|s| {
                self.margin <= 0.0 || !self.on_wall(DVec3::new(s.position[0], s.position[1], 0.0))
            })
            .cloned()
            .collect()
    }

    /// `p` if its cell is free for a robot of `radius_m` (the walls grown
    /// as `SpaceTimeAstar` grows them: by the radius and half a cell's
    /// diagonal), else the centre of the nearest such cell within `max_m`;
    /// None if there is none. Coarse cells grown that much close passages
    /// a robot can be in, as Qolo was between market stalls.
    fn free_near(&self, p: DVec3, radius_m: f64, max_m: f64) -> Option<DVec3> {
        let res = self.grid.resolution_m();
        let g = &self.grid.inflated(radius_m + res * 3f64.sqrt() * 0.5);
        let p = DVec3::new(p.x, p.y, self.z);
        let c = g.cell_of(p)?;
        if !g.is_occupied_cell(c) {
            return Some(p);
        }
        let n = (max_m / res).ceil() as i64;
        let [w, h, _] = g.dims();
        let mut best: Option<(f64, DVec3)> = None;
        for di in -n..=n {
            for dj in -n..=n {
                let (i, j) = (c[0] as i64 + di, c[1] as i64 + dj);
                if i < 0 || j < 0 || i >= w as i64 || j >= h as i64 {
                    continue;
                }
                let cell = [i as usize, j as usize, 0];
                if g.is_occupied_cell(cell) {
                    continue;
                }
                let q = g.cell_center(cell);
                let d = (q - p).truncate().length();
                if d <= max_m && best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, q));
                }
            }
        }
        best.map(|(_, q)| q)
    }

    /// How far a beam from `o` along (c, s) goes before a wall (or the
    /// map's edge), stepped at a fifth of a cell.
    fn range(&self, o: DVec3, c: f64, s: f64, max_m: f64) -> f64 {
        let step = self.grid.resolution_m() * 0.2;
        let mut r = step;
        while r < max_m {
            let p = DVec3::new(o.x + c * r, o.y + s * r, self.z);
            match self.grid.cell_of(p) {
                Some(cell) if !self.grid.is_occupied_cell(cell) => r += step,
                _ => return r,
            }
        }
        max_m
    }
}

/// The flags (see the module docs).
struct Options {
    radius: f64,
    speed: f64,
    response: f64,
    body_limits: Option<BodyLimits>,
    unknown_is_wall: bool,
    cell: f64,
    max_person_speed: f64,
    gate: f64,
    accel: f64,
    confirm: u32,
    expansions: usize,
    hard_expansions: usize,
    plan_budget_ms: f64,
    wall_margin: f64,
    clearance: f64,
    clearance_weight: f64,
    fallback_max_risk: f64,
    lost_s: f64,
    horizon_s: f64,
    velocity_sigma: f64,
    sigma_growth: f64,
    person_radius: f64,
    flow_cost: f64,
    commit: bool,
    lead_s: f64,
    past: Past,
    blind_lanes: bool,
    give_way_m: f64,
    learn_give_way: bool,
    give_way_search: bool,
    step_aside: Option<StepAside>,
    /// How near a wall ahead of them (m, from their centre) people turn.
    turn_at_walls: Option<Vec<f64>>,
    laser: Laser,
    footprint: Option<Footprint>,
    give_way_memory: Option<std::path::PathBuf>,
    blind: Blind,
    detect: Detect,
    ground: Option<climb::Climb>,
    survey: Option<survey::Survey>,
    find_place: bool,
}

/// `--step-aside [A,R,B,K,V,O]`: how people make room for the robot,
/// for the planner's search; without values, as people in CrowdBot's
/// markets do (`crowdbot_crossing --fit`).
fn step_aside(args: &[String]) -> Option<StepAside> {
    let i = args.iter().position(|a| a == "--step-aside")?;
    let crowd = StepAside {
        strength_mps2: 8.0,
        range_m: 0.3,
        behind: 0.35,
        spring_per_s2: 2.0,
        max_speed_mps: 1.0,
        max_offset_m: 2.0,
    };
    let Some(v) = args.get(i + 1).filter(|v| !v.starts_with("--")) else {
        return Some(crowd);
    };
    let v: Vec<f64> = v
        .split(',')
        .map(|x| x.parse().expect("--step-aside A,R,B,K,V,O"))
        .collect();
    assert!(v.len() == 6, "--step-aside A,R,B,K,V,O");
    Some(StepAside {
        strength_mps2: v[0],
        range_m: v[1],
        behind: v[2],
        spring_per_s2: v[3],
        max_speed_mps: v[4],
        max_offset_m: v[5],
    })
}

impl Options {
    /// The planner from the flags: `--expansions`, `--response`,
    /// `--limits`, `--plan-budget-ms`, `--clearance`, `--clearance-weight`,
    /// `--fallback-max-risk`, `--step-aside`.
    fn planner(&self) -> SpaceTimeAstar {
        SpaceTimeAstar {
            max_duration_s: 30.0,
            max_expansions: self.expansions,
            fallback_risk_weight_s: 50.0,
            response_s: self.response,
            body_limits: self.body_limits,
            max_search_s: self.plan_budget_ms * 1e-3,
            partial_on_budget: self.plan_budget_ms > 0.0,
            clearance_m: self.clearance,
            clearance_weight: self.clearance_weight,
            fallback_max_risk: self.fallback_max_risk,
            step_aside: self.step_aside,
            ..SpaceTimeAstar::default()
        }
    }

    fn parse(args: &[String]) -> Self {
        let value = |name: &str| {
            args.iter()
                .position(|a| a == name)
                .and_then(|i| args.get(i + 1))
        };
        let flag =
            |name: &str, default: f64| value(name).and_then(|s| s.parse().ok()).unwrap_or(default);
        let find_place = args.iter().any(|a| a == "--place");
        let lidar = value("--lidar").map_or("0,0,0.1", String::as_str);
        let lidar: Vec<f64> = (lidar.split(','))
            .map(|x| x.parse().expect("--lidar X,Y,Z"))
            .collect();
        let lidar = DVec3::from_slice(&lidar);
        Self {
            radius: flag("--radius", 0.35),
            speed: flag("--speed", 1.0),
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
            unknown_is_wall: args.iter().any(|a| a == "--unknown-is-wall"),
            cell: flag("--cell", 0.4),
            max_person_speed: flag("--max-person-speed", 0.0),
            gate: flag("--gate", 0.0),
            accel: flag("--accel", 1.0),
            confirm: flag("--confirm", 2.0) as u32,
            expansions: flag("--expansions", 60_000.0) as usize,
            hard_expansions: flag("--hard-expansions", 0.0) as usize,
            plan_budget_ms: flag("--plan-budget-ms", 0.0),
            wall_margin: flag("--wall-margin", 0.0),
            clearance: flag("--clearance", 0.0),
            clearance_weight: flag("--clearance-weight", 1.0),
            fallback_max_risk: flag("--fallback-max-risk", 1.0),
            lost_s: flag("--lost-s", 2.0),
            horizon_s: flag("--horizon", 6.0),
            velocity_sigma: flag("--velocity-sigma", 0.0),
            sigma_growth: flag("--sigma-growth", 0.15),
            person_radius: flag("--person-radius", PED_RADIUS_M),
            flow_cost: flag("--flow-cost", 0.0),
            commit: args.iter().any(|a| a == "--commit"),
            lead_s: flag("--lead-s", 0.0),
            past: (
                restart::Restart::new(flag("--restart", 0.0)),
                memory::Memory::new(flag("--remember", 0.0)),
                ways::Ways::new(flag("--learn-ways", 0.0)),
            ),
            blind_lanes: args.iter().any(|a| a == "--blind-lanes"),
            give_way_m: flag("--give-way", 0.0),
            learn_give_way: args.iter().any(|a| a == "--learn-give-way"),
            give_way_search: args.iter().any(|a| a == "--give-way-search"),
            step_aside: step_aside(args),
            turn_at_walls: args
                .iter()
                .any(|a| a == "--turn-at-walls")
                .then(|| turn::reaches(flag("--turn-m", 0.55), flag("--turn-spread", 0.0))),
            laser: Laser {
                fit_m: flag("--fit-radius", 0.0),
                fit_gaps: args.iter().any(|a| a == "--fit-gaps"),
                shins: args.iter().any(|a| a == "--shins"),
                find_shins: args.iter().any(|a| a == "--find-shins"),
                sigma_m: flag("--det-sigma", 0.1),
                ..LASER
            },
            footprint: value("--footprint")
                .map(|s| Footprint::parse(s).expect("--footprint '[[x, y], ...]'")),
            give_way_memory: args
                .iter()
                .position(|a| a == "--give-way-memory")
                .and_then(|i| args.get(i + 1))
                .map(std::path::PathBuf::from),
            blind: Blind {
                speed_mps: flag("--blind-speed", 0.0),
                p: flag("--blind-p", 0.5),
                range_m: flag("--blind-range", 3.0),
                run_m: flag("--blind-run", 0.4),
                body_m: 0.2,
                slow: args.iter().any(|a| a == "--blind-slow"),
            },
            detect: Detect {
                min_points: flag("--person-points", 10.0) as usize,
                min_height_m: flag("--person-height", 0.6),
                split: args.iter().any(|a| a == "--split"),
                split_link_m: flag("--split-link", 0.075),
            },
            survey: value("--survey").map(|file| {
                let mut survey = survey::Survey::new(file, lidar);
                if find_place {
                    survey.find_place();
                }
                survey
            }),
            find_place,
            ground: value("--ground").map(|file| {
                let text = std::fs::read_to_string(file).expect("--ground FILE");
                {
                    let mut climb = climb::Climb::new(&text, flag("--radius", 0.35), lidar)
                        .expect("--ground FILE");
                    climb.nods = flag("--nod", 0.0);
                    climb
                }
            }),
        }
    }
}

/// The scan of the laser at `o`, `yaw`, as (range, walls-only range) on the
/// detector's 360 map-frame beams: each takes the laser's nearest beam, or
/// nothing seen where the laser does not look.
fn resample(
    v: &serde_json::Value,
    map: &Map,
    o: DVec3,
    yaw: f64,
    laser: &Laser,
) -> Vec<(f64, f64)> {
    use std::f64::consts::{PI, TAU};
    let a0 = v["angle_min"].as_f64().expect("angle_min");
    let da = v["angle_increment"].as_f64().expect("angle_increment");
    let max = v["range_max"]
        .as_f64()
        .unwrap_or(laser.range_m)
        .min(laser.range_m);
    let raw: Vec<f64> = v["ranges"]
        .as_array()
        .expect("ranges")
        .iter()
        .map(|r| r.as_f64().filter(|r| r.is_finite()).unwrap_or(max).min(max))
        .collect();
    let wall: Vec<f64> = (0..BEAMS)
        .map(|k| {
            let a = -PI + TAU * k as f64 / BEAMS as f64;
            map.range(o, a.cos(), a.sin(), laser.range_m)
        })
        .collect();
    (0..BEAMS)
        .map(|k| {
            let a = -PI + TAU * k as f64 / BEAMS as f64;
            let local = (a - yaw - a0).rem_euclid(TAU);
            let i = (local / da).round() as usize;
            let r = raw.get(i).copied().unwrap_or(laser.range_m);
            // Against the walls of the beam and its two neighbours: a beam
            // past a wall's corner stops in the wall and not in the grid.
            let near = wall[(k + BEAMS - 1) % BEAMS]
                .min(wall[k])
                .min(wall[(k + 1) % BEAMS]);
            // A return within the margin of a map wall is that wall.
            if map.margin > 0.0
                && r < near
                && map.on_wall(DVec3::new(o.x + a.cos() * r, o.y + a.sin() * r, 0.0))
            {
                return (r, r);
            }
            (r, near)
        })
        .collect()
}

/// The tracks, with any faster than `max` (m/s, when above 0) standing
/// still: on real lidar in a crowd such speeds are mostly a track jumping
/// between people, and standing still forecasts them better.
fn capped(tracks: &[Track3DSnapshot], max: f64) -> Vec<Track3DSnapshot> {
    tracks
        .iter()
        .cloned()
        .map(|mut s| {
            if max > 0.0 && s.velocity[0].hypot(s.velocity[1]) > max {
                s.velocity = [0.0; 3].into();
            }
            s
        })
        .collect()
}

/// The forecast of people given with the frame (`"people": [[x, y, vx,
/// vy]]`, e.g. a dataset's reference tracks) instead of the brain's own:
/// each at constant velocity (standing still when faster than `max`, if
/// set), as `forecast_from_tracks` does with a track 0.1 m sure.
fn given_forecast(
    people: &serde_json::Value,
    t: f64,
    horizon_s: f64,
    max: f64,
    config: &TrackForecastConfig,
) -> ForecastSet {
    let steps = (horizon_s / config.dt_s).ceil() as usize;
    let agents = people
        .as_array()
        .expect("people")
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let n = |k: usize| p[k].as_f64().expect("person number");
            let start = DVec3::new(n(0), n(1), 0.0);
            let mut v = DVec3::new(n(2), n(3), 0.0);
            if max > 0.0 && v.length() > max {
                v = DVec3::ZERO;
            }
            let states = (0..=steps)
                .map(|k| {
                    let tau = (k as f64 * config.dt_s).min(horizon_s);
                    TimedState {
                        t_s: t + tau,
                        position_m: start + v * tau,
                        velocity_mps: v,
                    }
                })
                .collect();
            AgentForecast {
                agent_id: i as u64,
                radius_m: config.radius_m,
                half_height_m: 0.0,
                sigma0_m: 0.1,
                sigma_growth_mps: config.sigma_growth_mps,
                modes: vec![TrajectoryMode {
                    probability: 1.0,
                    states,
                }],
            }
        })
        .collect();
    ForecastSet {
        created_at_s: t,
        horizon_s,
        agents,
    }
}

/// People among a cloud's points seen from above (`points`, the robot's
/// frame), for a 3D lidar: the points off the map's walls, joined when
/// within 0.3 m of each other; a group of at least 10 points up to 1.2 m
/// across, and (when the points have heights) at least 0.6 m from its
/// lowest point to its highest, is a person, at its middle. Unlike the
/// nearest return per beam, this keeps the points of people seen past
/// others' shoulders or between them, by the lidar's other rings; the
/// height leaves out bags, carts' edges and what lies on stalls.
fn detect_points(v: &serde_json::Value, map: &Map, o: DVec3, yaw: f64, d: &Detect) -> Vec<DVec3> {
    let (c, s) = (yaw.cos(), yaw.sin());
    let pts: Vec<DVec3> = v["points"]
        .as_array()
        .expect("points")
        .iter()
        .map(|p| {
            let (x, y) = (p[0].as_f64().expect("x"), p[1].as_f64().expect("y"));
            let z = p.get(2).and_then(|z| z.as_f64()).unwrap_or(f64::NAN);
            DVec3::new(o.x + c * x - s * y, o.y + s * x + c * y, z)
        })
        .filter(|p| !map.on_wall(*p))
        .collect();
    people_of(pts, d)
        .iter()
        .map(|g| flat(g.iter().copied().sum::<DVec3>() / g.len() as f64))
        .collect()
}

/// The groups of `pts` that are people (see `detect_points`).
fn people_of(pts: Vec<DVec3>, d: &Detect) -> Vec<Vec<DVec3>> {
    let mut people = Vec::new();
    // Groups too wide for one person are people standing close: with
    // `split`, joined again at half the distance, down to `split_link_m`.
    let mut todo = vec![(pts, 0.3)];
    while let Some((pts, link)) = todo.pop() {
        for g in groups(&pts, link) {
            let (lo, hi) = g
                .iter()
                .fold((g[0], g[0]), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
            let tall = hi.z - lo.z >= d.min_height_m || lo.z.is_nan();
            let wide = flat(lo).distance(flat(hi)) > 1.2;
            if wide && d.split && link / 2.0 >= d.split_link_m - 1e-9 {
                todo.push((g, link / 2.0));
            } else if g.len() >= d.min_points && !wide && tall {
                people.push(g);
            }
        }
    }
    people
}

fn flat(p: DVec3) -> DVec3 {
    p.truncate().extend(0.0)
}

/// Points joined when within `link` of each other on the ground
/// (union-find over a `link` grid).
fn groups(pts: &[DVec3], link: f64) -> Vec<Vec<DVec3>> {
    let key = |p: &DVec3| ((p.x / link).floor() as i64, (p.y / link).floor() as i64);
    let mut by_cell: std::collections::HashMap<(i64, i64), Vec<usize>> = Default::default();
    for (i, p) in pts.iter().enumerate() {
        by_cell.entry(key(p)).or_default().push(i);
    }
    let mut parent: Vec<usize> = (0..pts.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (i, p) in pts.iter().enumerate() {
        let (kx, ky) = key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for &j in by_cell.get(&(kx + dx, ky + dy)).map_or(&[][..], |v| v) {
                    if j < i && flat(pts[j]).distance(flat(*p)) < link {
                        let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                        parent[a] = b;
                    }
                }
            }
        }
    }
    let mut out: std::collections::HashMap<usize, Vec<DVec3>> = Default::default();
    for (i, p) in pts.iter().enumerate() {
        let r = root(&mut parent, i);
        out.entry(r).or_default().push(*p);
    }
    out.into_values().collect()
}

/// What makes a group of points a person (`detect_points`).
#[derive(Clone, Copy)]
struct Detect {
    min_points: usize,
    min_height_m: f64,
    split: bool,
    split_link_m: f64,
}

/// The planner's plan from the robot's pose. With `hard_expansions` (and
/// no body response or limits, so the start's velocity does not matter):
/// the search that rejects risk gets only that many cells, and when it
/// finds no plan the least-risk search gets the full budget; without it,
/// both get the full budget. With a `footprint` the full search does all.
fn plan(
    planner: &SpaceTimeAstar,
    hard_expansions: usize,
    problem: &NavProblem,
    (vel, yaw): (DVec3, f64),
    (field, footprint): (Option<&CostField>, Option<(&Footprint, Option<f64>)>),
) -> Result<(Trajectory3, Option<Vec<f64>>), robot_stack::foresight::ForesightError> {
    let free_start = planner.response_s <= 0.0 && planner.body_limits.is_none();
    if hard_expansions == 0 || !free_start || footprint.is_some() {
        return planner
            .plan_to_pose_facing(problem, (vel, yaw), field, footprint)
            .map(|(tr, facing)| (tr, footprint.map(|_| facing)));
    }
    let hard = SpaceTimeAstar {
        max_expansions: hard_expansions,
        fallback_risk_weight_s: 0.0,
        partial_on_budget: false,
        ..*planner
    };
    match hard.plan_from_pose_with(problem, vel, yaw, field) {
        Err(robot_stack::foresight::ForesightError::NoSolution(_)) => {
            planner.plan_least_risk(problem)
        }
        r => r,
    }
    .map(|tr| (tr, None))
}

/// With a footprint, which way the robot faces at each of `points` (as
/// `sample` gives them): that of the plan's move under way then.
fn facing_at(tr: &Trajectory3, facing: &[f64], points: &[[f64; 3]]) -> Vec<f64> {
    points
        .iter()
        .map(|&[t, _, _]| {
            let last = facing.len() - 1;
            let i = tr.waypoints.iter().position(|w| w.t_s >= t).unwrap_or(last);
            facing[i.clamp(1, last)]
        })
        .collect()
}

/// 3 s of the plan every 0.1 s from `t`, as `[t, x, y]`.
fn sample(tr: &Trajectory3, t: f64) -> Vec<[f64; 3]> {
    (0..=30)
        .filter_map(|k| {
            let tt = t + 0.1 * f64::from(k);
            tr.position_at(tt).map(|q| [tt, q.x, q.y])
        })
        .collect()
}

/// `[x, y]` as a point in the plane.
fn point(v: &serde_json::Value) -> Option<DVec3> {
    let a = v.as_array()?;
    Some(DVec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, 0.0))
}

/// `planner` with its body limits no faster than `speed` (m/s), its search
/// taking people to give way within `give_way_m`.
fn capped_planner(planner: &SpaceTimeAstar, speed: f64, give_way_m: f64) -> SpaceTimeAstar {
    SpaceTimeAstar {
        give_way_m,
        body_limits: planner.body_limits.map(|b| BodyLimits {
            forward_mps: b.forward_mps.min(speed),
            sideways_mps: b.sideways_mps.min(speed),
            backward_mps: b.backward_mps.min(speed),
            ..b
        }),
        ..*planner
    }
}

/// Confirmed and lost tracks as `[x, y, vx, vy]`.
/// The frame's people into `senses`; where each beam ended (none with a
/// point cloud).
fn sense(
    senses: &mut Senses,
    v: &serde_json::Value,
    map: &Map,
    (o, yaw, t): (DVec3, f64, f64),
    (eye, look): (DVec3, f64),
    laser: &Laser,
    (detect, ground): (&Detect, Option<&climb::Climb>),
) -> Vec<f64> {
    if let (Some(ground), true) = (ground, v.get("points").is_some()) {
        // Of a body the lidar has the near side: its middle is further on.
        let middle = |g: Vec<DVec3>| {
            let near = flat(g.iter().copied().sum::<DVec3>() / g.len() as f64);
            near + (near - eye).normalize_or_zero() * 0.8 * PED_RADIUS_M
        };
        let people = people_of(ground.off_ground(v, o, yaw), detect);
        senses.track(people.into_iter().map(middle).collect(), t);
        return Vec::new();
    }
    if v.get("points").is_some() {
        senses.track(detect_points(v, map, o, yaw, detect), t);
        return Vec::new();
    }
    let beams = resample(v, map, eye, look, laser);
    senses.observe(eye, &beams, t);
    beams.iter().map(|b| b.0).collect()
}

/// Where on the map the laser is and looks, the robot at `o`, `yaw`.
fn laser_at(v: &serde_json::Value, o: DVec3, yaw: f64) -> (DVec3, f64) {
    let on_robot = |k: usize| v["laser"][k].as_f64().unwrap_or(0.0);
    let (x, y, (s, c)) = (on_robot(0), on_robot(1), yaw.sin_cos());
    let eye = DVec3::new(o.x + c * x - s * y, o.y + s * x + c * y, o.z);
    (eye, yaw + on_robot(2))
}

/// `speed`, or with `--blind-slow` and a goal, as slow as the openings to
/// the unseen ahead call for (`support/blind.rs`), told in `blind_cap`.
fn slowed_near_hidden(
    reply: &mut serde_json::Value,
    blind: &Blind,
    map: &Map,
    people: &[Track3DSnapshot],
    (o, eye, goal): (DVec3, DVec3, Option<(DVec3, Option<f64>)>),
    ranges: &[f64],
    speed: f64,
) -> f64 {
    let (true, Some((g, _))) = (blind.slow, goal) else {
        return speed;
    };
    let near: Vec<DVec3> = people
        .iter()
        .map(|p| DVec3::new(p.position.x, p.position.y, 0.0))
        .collect();
    let spots = openings(&map.grid, &map.known_free, eye, ranges, &near, blind);
    let cap = blind_cap(&spots, o, g, speed);
    reply["blind_cap"] = serde_json::json!(cap);
    cap
}

/// `forecast` and, with `--blind-speed`, the people who may be where the
/// laser (`ranges`, from where it is, `eye`) cannot see; with `lanes`
/// (`--blind-lanes`), only where people have been seen walking.
fn with_hidden(
    mut forecast: ForecastSet,
    map: &Map,
    eye: DVec3,
    ranges: &[f64],
    (blind, lanes): (&Blind, Option<&flow::Flow>),
) -> ForecastSet {
    let tracked: Vec<DVec3> = forecast
        .agents
        .iter()
        .filter_map(|a| {
            a.modes
                .first()
                .and_then(|m| m.position_at(forecast.created_at_s))
        })
        .collect();
    let next = forecast
        .agents
        .iter()
        .map(|a| a.agent_id + 1)
        .max()
        .unwrap_or(0)
        + (1 << 32);
    let hidden = hidden_people(
        &map.grid,
        &map.known_free,
        map.z,
        eye,
        ranges,
        &tracked,
        forecast.created_at_s,
        PED_RADIUS_M,
        blind,
        next,
    );
    forecast.agents.extend(hidden.into_iter().filter(|a| {
        lanes.is_none_or(|f| {
            a.modes
                .first()
                .and_then(|m| m.states.first())
                .is_some_and(|s| f.walked(s.position_m))
        })
    }));
    forecast
}

/// `--give-way`'s reach, or with `--learn-give-way` (and no `--give-way`)
/// what this frame's people add to what has been seen of them giving way
/// (`support/yielding.rs`).
fn learnt_give_way(
    yielding: &mut yielding::Yielding,
    learn: bool,
    people: &[Track3DSnapshot],
    (robot, t): (DVec3, f64),
    given_m: f64,
) -> f64 {
    if !learn || given_m > 0.0 {
        return given_m;
    }
    let seen: Vec<yielding::Seen> = people
        .iter()
        .filter(|s| s.lifecycle == TrackLifecycleState::Confirmed)
        .map(|s| {
            let (p, v) = (s.position, s.velocity);
            (s.track_id.value(), [p[0], p[1]], [v[0], v[1]])
        })
        .collect();
    let before = yielding.reach_m();
    yielding.observe(&seen, [robot.x, robot.y], t);
    let reach = yielding.reach_m();
    if (reach - before).abs() > 1e-9 {
        let (stood, passed) = yielding.counts();
        eprintln!("nav_brain: at {t:.1} s people give way within {reach:.2} m ({stood} stood for the robot, {passed} walked on past)");
    }
    reach
}

/// Whether a track is told, and forecast: not a tentative one.
fn shown(s: &&Track3DSnapshot) -> bool {
    matches!(
        s.lifecycle,
        TrackLifecycleState::Confirmed | TrackLifecycleState::Lost
    )
}

fn tracks(snapshots: &[Track3DSnapshot]) -> Vec<[f64; 4]> {
    snapshots
        .iter()
        .filter(shown)
        .map(|s| [s.position[0], s.position[1], s.velocity[0], s.velocity[1]])
        .collect()
}

/// The plan to the goal into `reply`: `plan` (sampled), `plan_partial`
/// when the budget ran out short of the goal, `plan_error`, `plan_ms`.
fn reply_plan(
    reply: &mut serde_json::Value,
    planner: &SpaceTimeAstar,
    hard_expansions: usize,
    problem: &NavProblem,
    (vel, yaw): (DVec3, f64),
    shape: (Option<&CostField>, Option<(&Footprint, Option<f64>)>),
) {
    let started = std::time::Instant::now();
    match plan(planner, hard_expansions, problem, (vel, yaw), shape) {
        Ok((tr, facing)) => {
            let points = sample(&tr, problem.start_t_s);
            if let Some(facing) = facing.filter(|f| f.len() > 1) {
                reply["facing"] = serde_json::json!(facing_at(&tr, &facing, &points));
            }
            // The plan's highest collision probability on its own forecast
            // (over `risk_threshold`: the least-risk fallback's plan).
            let risk = points
                .iter()
                .map(|&[t, x, y]| {
                    problem.forecast.collision_probability(
                        DVec3::new(x, y, problem.start_m.z),
                        problem.robot_radius_m,
                        t,
                    )
                })
                .fold(0.0, f64::max);
            reply["plan"] = serde_json::json!(points);
            reply["plan_risk"] = serde_json::json!(risk);
            // Out of budget: a start toward the goal, not all the way.
            let end = tr.end_position_m().unwrap_or(problem.start_m);
            if !problem.at_goal(end) {
                reply["plan_partial"] = serde_json::json!(true);
            }
        }
        Err(e) => {
            reply["plan"] = serde_json::json!([]);
            reply["plan_error"] = serde_json::json!(e.to_string());
        }
    }
    reply["plan_ms"] = serde_json::json!(started.elapsed().as_secs_f64() * 1e3);
}

/// A path asked for on its own (Nav2's ComputePathToPose) into `reply`:
/// all of it as `path`, or `path_error`, and `path_ms`; from the robot
/// (as it moves) unless `from_given`; the goal stays as it is.
fn reply_path(
    reply: &mut serde_json::Value,
    planner: &SpaceTimeAstar,
    hard_expansions: usize,
    problem: &NavProblem,
    from_given: bool,
    (vel, yaw): (DVec3, f64),
    shape: (Option<&CostField>, Option<(&Footprint, Option<f64>)>),
) {
    let started = std::time::Instant::now();
    let found = match (from_given, shape.1) {
        (true, None) => planner.plan(problem),
        (true, footprint) => planner.plan_to_pose(problem, (DVec3::ZERO, 0.0), None, footprint),
        (false, _) => plan(planner, hard_expansions, problem, (vel, yaw), shape).map(|(tr, _)| tr),
    };
    match found {
        Ok(tr) => {
            reply["path"] = serde_json::json!(tr
                .waypoints
                .iter()
                .map(|w| [w.t_s, w.position_m.x, w.position_m.y])
                .collect::<Vec<_>>());
        }
        Err(e) => {
            reply["path"] = serde_json::json!([]);
            reply["path_error"] = serde_json::json!(e.to_string());
        }
    }
    reply["path_ms"] = serde_json::json!(started.elapsed().as_secs_f64() * 1e3);
}

/// The tracker from the flags: `--gate`, `--accel`, `--confirm`, `--lost-s`.
fn tracker_config(gate: f64, accel: f64, confirm: u32, lost_s: f64) -> Cartesian3DTrackerConfig {
    let mut tracker = Cartesian3DTrackerConfig {
        max_association_distance_m: Some(gate).filter(|g| *g > 0.0),
        accel_spectral_density: accel,
        ..Default::default()
    };
    tracker.common.confirm_min_observation_times = confirm;
    tracker.common.lost_to_delete_ns = (lost_s * 1e9) as i64;
    tracker
}

/// The robot's laser as the brain models it.
const LASER: Laser = Laser {
    beams: BEAMS,
    range_m: 8.0,
    noise_m: 0.0,
    legs: false,
    fit_m: 0.0,
    fit_gaps: false,
    shins: false,
    find_shins: false,
    sigma_m: 0.1,
};

/// From one place to another through `map` and the people of `forecast`, from
/// `t` on, for a robot of `radius` that fits `snap_m` off walls.
fn nav_problem(
    map: &Map,
    forecast: &Arc<ForecastSet>,
    (from, to): (DVec3, DVec3),
    t: f64,
    (radius, snap_m): (f64, f64),
    speed: f64,
) -> NavProblem {
    let free = |p: DVec3| {
        map.free_near(p, snap_m, SNAP_M)
            .unwrap_or(DVec3::new(p.x, p.y, map.z))
    };
    NavProblem {
        map: Arc::clone(&map.grid),
        forecast: Arc::clone(forecast),
        start_m: free(from),
        start_t_s: t,
        goal_m: free(to),
        goal_tolerance_m: 0.4,
        robot_radius_m: radius,
        limits: KinematicLimits {
            max_speed_mps: speed,
            max_vertical_speed_mps: 0.0,
        },
        risk_threshold: 0.05,
    }
}

#[allow(clippy::too_many_lines)]
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let options = Options::parse(&args);
    let planner = options.planner();
    let Options {
        radius,
        speed,
        unknown_is_wall,
        cell,
        max_person_speed,
        gate,
        accel,
        confirm,
        hard_expansions,
        wall_margin,
        lost_s,
        horizon_s,
        velocity_sigma,
        sigma_growth,
        person_radius,
        flow_cost,
        commit,
        lead_s,
        mut past,
        blind_lanes,
        give_way_m,
        learn_give_way,
        give_way_search,
        turn_at_walls,
        laser,
        mut footprint,
        give_way_memory,
        blind,
        detect,
        mut ground,
        mut survey,
        find_place,
        ..
    } = options;
    let mut senses = Senses::with_tracker(laser, tracker_config(gate, accel, confirm, lost_s));
    let config = forecast_config(person_radius, sigma_growth, velocity_sigma);
    let (mut map, mut goal): (Option<Map>, Option<Goal>) = (None, None);
    // The last plan sent, [t, x, y]: where people who give way see the robot.
    let mut last_plan: Vec<[f64; 3]> = Vec::new();
    let mut flow = flow::Flow::new(flow_cost, blind_lanes);
    let mut yielding = yielding::Yielding::new(give_way_memory);
    let mut out = std::io::stdout().lock();
    for line in std::io::stdin().lock().lines() {
        let line = line.expect("stdin");
        let v: serde_json::Value = serde_json::from_str(&line).expect("json line");
        let held = (&mut map, &mut goal, &mut footprint);
        if setting(&v, held, (wall_margin, unknown_is_wall, cell)) {
            continue;
        }
        let (mut found, mut lost) = (None, false);
        if let (Some(survey), true) = (&mut survey, v.get("points").is_some()) {
            let f = |k: &str| v[k].as_f64().expect("number");
            let at = survey.see(&v, DVec3::new(f("x"), f("y"), 0.0), f("yaw"), f("t"));
            found = find_place.then_some(at);
            lost = survey.lost();
        } else if let (Some(ground), true) = (&mut ground, find_place && v.get("points").is_some())
        {
            let f = |k: &str| v[k].as_f64().expect("number");
            let at = DVec3::new(f("x"), f("y"), 0.0);
            found = Some(ground.place(&v, at, f("yaw"), f("t")));
            lost = ground.lost();
        }
        let Some(map) = &map else {
            let mut reply = serde_json::json!({ "tracks": [], "plan": [] });
            tell_place(&mut reply, found, lost);
            writeln!(out, "{reply}").expect("stdout");
            out.flush().expect("flush");
            continue;
        };
        let f = |k: &str| v[k].as_f64().expect("number");
        let t = f("t");
        let (o, yaw) = found.unwrap_or_else(|| (DVec3::new(f("x"), f("y"), 0.0), f("yaw")));
        let gone = ground.as_mut().filter(|_| v.get("points").is_some());
        let gone = gone.map(|g| g.look(&v, (o, yaw), t).to_vec());
        let vel = velocity(&v);
        let eye = laser_at(&v, o, yaw);
        let ranges = sense(
            &mut senses,
            &v,
            map,
            (o, yaw, t),
            eye,
            &laser,
            (&detect, ground.as_ref()),
        );
        // The tracks the forecast is made of (not tentative ones).
        let people = map.off_walls(&senses.snapshots);
        let mut seen = tracks(&people);
        flow.observe(&map.grid, &seen, t);
        let turn: Option<Turn> = turn_at_walls.as_deref().map(|m| (map, &flow, m));
        let look = (eye.0, &ranges[..]);
        observe_past(
            &mut past,
            &senses.snapshots,
            (t, horizon_s),
            look,
            &config,
            turn,
        );
        past.2.told(people.iter().filter(shown), &mut seen, t);
        let give_way_m =
            learnt_give_way(&mut yielding, learn_give_way, &people, (o, t), give_way_m);
        let mut reply = serde_json::json!({ "tracks": seen, "give_way_m": give_way_m });
        tell_place(&mut reply, found, lost);
        let speed = zone_speed(&v, speed);
        let at = (o, eye.0, goal);
        let speed = slowed_near_hidden(&mut reply, &blind, map, &people, at, &ranges, speed);
        let search_m = if give_way_search { give_way_m } else { 0.0 };
        let planner = capped_planner(&planner, speed, search_m);
        let path_to = v.get("path_to").and_then(point);
        // Asked to, or as there is a hole in its way.
        let cut = ground.as_ref().is_some_and(climb::Climb::cut);
        let want_plan = (cut || v["plan"].as_bool().unwrap_or(false)) && goal.is_some();
        if let Some(ground) = &mut ground {
            let gone = gone.unwrap_or_default().into_iter();
            let gone: Vec<[f64; 2]> = gone.map(Into::into).collect();
            if !gone.is_empty() {
                reply["drops"] = serde_json::json!(gone);
            }
            let mut ahead = forecast_from_tracks(&people, t, 20.0, &config);
            past.0.split(&mut ahead);
            let goal = goal.filter(|_| want_plan).map(|g| g.0);
            reply_climb(
                &mut reply,
                ground,
                ahead,
                (&v, o, goal, path_to),
                (t, speed),
            );
            writeln!(out, "{reply}").expect("stdout");
            out.flush().expect("flush");
            continue;
        }
        let forecast = (want_plan || path_to.is_some()).then(|| {
            Arc::new(match v.get("people") {
                Some(people) => {
                    let mut given = given_forecast(people, t, horizon_s, max_person_speed, &config);
                    turn_before_walls(&mut given, turn);
                    given
                }
                None => with_hidden(
                    tracked_forecast(
                        &capped(&people, max_person_speed),
                        (t, horizon_s),
                        &config,
                        (give_way_m - search_m, lead_s),
                        &last_plan,
                        (o, turn),
                        &past,
                    ),
                    map,
                    eye.0,
                    &ranges,
                    (&blind, blind_lanes.then_some(&flow)),
                ),
            })
        });
        // Off walls as the planner needs: with a footprint, its inscribed radius.
        let snap_m = footprint.as_ref().map_or(radius, Footprint::inscribed_m);
        let problem = |from: DVec3, to: DVec3| {
            let forecast = forecast.as_ref().expect("forecast");
            nav_problem(map, forecast, (from, to), t, (radius, snap_m), speed)
        };
        if let (true, Some((g, heading))) = (want_plan, goal) {
            reply_plan(
                &mut reply,
                &planner,
                hard_expansions,
                &problem(o, g),
                (vel, yaw),
                (flow.field(), footprint.as_ref().map(|f| (f, heading))),
            );
        }
        if let Some(to) = path_to {
            let from = v.get("path_from").and_then(point);
            let problem = problem(from.unwrap_or(o), to);
            reply_path(
                &mut reply,
                &planner,
                hard_expansions,
                &problem,
                from.is_some(),
                (vel, yaw),
                (flow.field(), footprint.as_ref().map(|f| (f, None))),
            );
        }
        if want_plan {
            if let (true, Some(fc)) = (commit, &forecast) {
                keep_last(&mut reply, &last_plan, fc, (t, o, map.z), radius);
            }
            last_plan = serde_json::from_value(reply["plan"].clone()).unwrap_or_default();
        }
        writeln!(out, "{reply}").expect("stdout");
        out.flush().expect("flush");
    }
    if let Some(survey) = survey {
        survey.write();
    }
}

/// With `--place`: where the robot is, and whether it is lost, into `reply`.
fn tell_place(reply: &mut serde_json::Value, found: Option<(DVec3, f64)>, lost: bool) {
    if let Some((o, yaw)) = found {
        reply["at"] = serde_json::json!([o.x, o.y, yaw]);
        reply["lost"] = serde_json::json!(lost);
    }
}

/// With `--ground`: the plan to `goal` and the path to `path_to`, of those
/// that are asked for, into `reply`.
fn reply_climb(
    reply: &mut serde_json::Value,
    ground: &mut climb::Climb,
    ahead: ForecastSet,
    (v, o, mut goal, path_to): (&serde_json::Value, DVec3, Option<DVec3>, Option<DVec3>),
    when: (f64, f64),
) {
    if ground.lost() {
        let at = ground.may_be().into_iter().map(|(o, yaw)| [o.x, o.y, yaw]);
        reply["may_be"] = serde_json::json!(at.collect::<Vec<_>>());
        // It does not know where from: it goes to see that first.
        let yaw = reply["at"][2].as_f64().unwrap_or(0.0);
        if let Some(to) = goal.and_then(|_| ground.seek((o, yaw), when.0)) {
            let when = (when.0, climb::Climb::looks_mps(when.1));
            ground.plan(reply, ahead, (o, to), when, false);
            goal = None;
        }
        for (asked, of) in [(goal.is_some(), "plan"), (path_to.is_some(), "path")] {
            if asked {
                reply[of] = serde_json::json!([]);
                reply[format!("{of}_error")] =
                    serde_json::json!("lost: what it sees is not on its map here");
            }
        }
        return;
    }
    if let Some(to) = path_to {
        let from = v.get("path_from").and_then(point).unwrap_or(o);
        ground.plan(reply, ahead.clone(), (from, to), when, true);
    }
    if let Some(goal) = goal {
        ground.plan(reply, ahead, (o, goal), when, false);
    }
}

/// Where to go, and the heading to end at there (a third number in the
/// `goal` line), which the plan respects with a footprint.
type Goal = (DVec3, Option<f64>);

/// A line that sets the map, the goal or the footprint (and gets no reply):
/// whether `v` was one.
fn setting(
    v: &serde_json::Value,
    (map, goal, footprint): (&mut Option<Map>, &mut Option<Goal>, &mut Option<Footprint>),
    (margin, unknown_is_wall, cell): (f64, bool, f64),
) -> bool {
    if let Some(m) = v.get("map") {
        *map = Some(Map {
            margin,
            ..Map::from_json(m, unknown_is_wall, cell)
        });
    } else if let Some(g) = v.get("goal") {
        *goal = point(g).map(|at| (at, g.get(2).and_then(serde_json::Value::as_f64)));
    } else if let Some(outline) = v.get("footprint") {
        *footprint = Footprint::parse(&outline.to_string());
    } else {
        return false;
    }
    true
}

/// The robot's velocity in a frame (`vx`, `vy`; 0 if not given).
fn velocity(v: &serde_json::Value) -> DVec3 {
    let c = |k: &str| v[k].as_f64().unwrap_or(0.0);
    DVec3::new(c("vx"), c("vy"), 0.0)
}

/// With `--commit`: the rest of `last` in place of the reply's plan when
/// that turns back from it and `last` is no riskier (see `commit`).
fn keep_last(
    reply: &mut serde_json::Value,
    last: &[[f64; 3]],
    forecast: &ForecastSet,
    (t, here, z): (f64, DVec3, f64),
    radius: f64,
) {
    let Ok(new) = serde_json::from_value::<Vec<[f64; 3]>>(reply["plan"].clone()) else {
        return;
    };
    if new.is_empty() {
        return;
    }
    let risk = |p: &[[f64; 3]]| {
        p.iter()
            .map(|&[tt, x, y]| forecast.collision_probability(DVec3::new(x, y, z), radius, tt))
            .fold(0.0, f64::max)
    };
    if let Some(rest) = commit::keep(last, &new, t, here, risk, 0.05) {
        reply["plan_risk"] = serde_json::json!(risk(&rest));
        reply["plan"] = serde_json::json!(rest);
        reply["plan_kept"] = serde_json::json!(true);
    }
}

/// The speed for this frame's plans: `speed`, or the limit of a speed zone the
/// robot is in.
fn zone_speed(v: &serde_json::Value, speed: f64) -> f64 {
    v["max_speed"]
        .as_f64()
        .filter(|c| *c > 0.0)
        .map_or(speed, |c| c.min(speed))
}

/// A track and its velocity over the ground.
fn velocity_of(s: &Track3DSnapshot) -> (u64, DVec3) {
    let v = DVec3::new(s.velocity[0], s.velocity[1], 0.0);
    (s.track_id.value(), v)
}

/// How tracked people are forecast: as `radius` (m), their position
/// error growing at `growth` (m/s), velocity error up to `velocity_sigma`.
fn forecast_config(radius: f64, growth: f64, velocity_sigma: f64) -> TrackForecastConfig {
    TrackForecastConfig {
        radius_m: radius,
        dt_s: 0.1,
        sigma_growth_mps: growth,
        include_tentative: false,
        velocity_sigma_cap_mps: velocity_sigma,
    }
}

/// The map, where people walk on it, and how far before its walls they turn (m).
type Turn<'a> = (&'a Map, &'a flow::Flow, &'a [f64]);

/// What is kept of people from scan to scan: how they walked before they
/// stopped, who is out of sight, and which ways they walk.
type Past = (restart::Restart, memory::Memory, ways::Ways);

/// The tracks of a scan at `t`, from `look` (where from, ranges), into `past`.
fn observe_past(
    (restart, memory, ways): &mut Past,
    tracks: &[Track3DSnapshot],
    (t, horizon_s): (f64, f64),
    look: (DVec3, &[f64]),
    config: &TrackForecastConfig,
    turn: Option<Turn>,
) {
    ways.observe(tracks, t, look);
    restart.observe(tracks.iter().map(velocity_of), t);
    memory.observe(tracks, t, look, |id, (since, p, v)| {
        let from = serde_json::json!([[p.x, p.y, v.x, v.y]]);
        let mut ways = given_forecast(&from, since, 2.0 * horizon_s, 0.0, config);
        turn_before_walls(&mut ways, turn);
        let mut agent = ways.agents.remove(0);
        agent.agent_id = id;
        agent
    });
}

/// People who would walk into the map's walls turn before them
/// (`support/turn.rs`).
fn turn_before_walls(forecast: &mut ForecastSet, turn: Option<Turn>) {
    if let Some((map, flow, reaches_m)) = turn {
        let ahead = |p, v, reach| map.wall_ahead(p, v, reach);
        turn::turn_at_walls(forecast, reaches_m, &ahead, &|p| flow.walked(p));
    }
}

/// The forecast of the tracked people over `horizon_s`; with `turn`, as people
/// who turn before the map's walls (`support/turn.rs`); with
/// `give_way_m`, as people who stand for the robot on its last plan
/// (`support/give_way.rs`).
fn tracked_forecast(
    people: &[Track3DSnapshot],
    (t, horizon_s): (f64, f64),
    config: &TrackForecastConfig,
    (give_way_m, lead_s): (f64, f64),
    last_plan: &[[f64; 3]],
    (here, turn): (DVec3, Option<Turn>),
    (restart, memory, ways): &Past,
) -> ForecastSet {
    let mut forecast = forecast_from_tracks(people, t, horizon_s, config);
    restart.split(&mut forecast);
    ways.split(&mut forecast);
    turn_before_walls(&mut forecast, turn);
    memory.add(&mut forecast);
    if give_way_m > 0.0 {
        give_way(&mut forecast, give_way_m, |tt| on_plan(last_plan, tt, here));
    }
    lead::lead(&mut forecast, lead_s);
    forecast
}

/// Where `plan` ([t, x, y]) has the robot at `t`: its ends before and
/// after, `here` without a plan.
fn on_plan(plan: &[[f64; 3]], t: f64, here: DVec3) -> DVec3 {
    let at = |p: &[f64; 3]| DVec3::new(p[1], p[2], here.z);
    match plan.iter().position(|p| p[0] >= t) {
        None => plan.last().map_or(here, at),
        Some(0) => at(&plan[0]),
        Some(k) => {
            let (a, b) = (&plan[k - 1], &plan[k]);
            let f = ((t - a[0]) / (b[0] - a[0]).max(1e-9)).clamp(0.0, 1.0);
            at(a).lerp(at(b), f)
        }
    }
}
