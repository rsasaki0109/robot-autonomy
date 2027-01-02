//! `--ground FILE` for `nav_brain.rs`: ground that is not flat (stairs,
//! ramps, a loft), for a robot that can climb it and has a 3D lidar.
//!
//! FILE is the top of what stands in each cell, in the map's frame:
//! `# origin: X Y` (m, the first cell's corner; else 0 0), then
//! `nx ny resolution`, then ny lines of nx heights (m), southernmost first
//! (`HeightField::from_text`). One height a place: no floor above another.
//! A line `# unseen: H` before them says that H stands for what was never
//! seen: a wall to plan round, but nothing to tell by whether it is lost.
//!
//! - **Where it can go:** where a plane laid on the tops under its body is
//!   no steeper than 31 degrees and nothing sticks out of it by 0.2 m: up
//!   stairs, not off their side, over an edge or through a rail.
//! - **People:** points over 0.15 m above the tops round them. How high the
//!   robot's body is, which odometry drifts in, is what puts most points
//!   on the ground.
//! - **Plan:** `TerrainSpaceTimeAstar` among the people's forecasts,
//!   on the ground; again on a narrower forecast when no way is safe, before
//!   the least risky one. As `examples/stairs_laser.rs`, where it is
//!   measured, and as the live demo.

use std::sync::Arc;

use glam::{DVec2, DVec3};

use crate::drops::Drops;
use crate::lost::{
    carried, every, from, likely, same, weigh, Air, Guesses, Shares, Stand, Watch, FEWEST, WHOLE,
};
use crate::place::{from_text, of_tops, Walls};
use crate::seek::seek;
use robot_stack::foresight::{
    AgentForecast, ForecastSet, ForesightError, TimedState, WorldForecast,
};
use robot_stack::navigation::{
    forecast_on_ground, HeightField, TerrainSpaceTimeAstar, TerrainVehicle, TimedTerrainPath,
    TimedTerrainProblem,
};

/// A person, upright (m).
const TALL_M: f64 = 1.7;
const BODY_M: f64 = 0.25;
/// The steepest it walks (m a metre), and what may stick out of a slope (m).
const STEEP: f64 = 0.6;
const ROUGH_M: f64 = 0.2;
/// Where it cannot stand, the planner's ground is this high (m).
const NOT_THERE_M: f64 = 1e3;
/// It has floor so far round it where it is first put (m): nearer than it can
/// see any.
const FIRST_M: f64 = 1.5;
/// So fast at most onto floor it has not seen (m/s), looking so far ahead (m),
/// but not with people so near (m): it has to get out of their way.
const UNSEEN_MPS: f64 = 0.35;
const AHEAD_M: f64 = 0.6;
const ALONE_M: f64 = 3.0;
/// It looks at once for another way if it would come to a drop so soon (s).
const CUT_S: f64 = 3.0;
/// So much further from a drop it stays where there is room for it (m): as it
/// turns back for someone it goes on a little past its plan.
const ROOM_M: f64 = 0.15;
/// What stands higher than this over the ground beside it is a wall (m).
const WALL_M: f64 = 1.2;
/// It nods to see floor on its way so near and so far (m), no longer than this
/// (s), and again only so far on (m) or for floor so far round from there (rad).
const NOD_M: (f64, f64) = (0.35, 1.3);
const NOD_S: f64 = 1.2;
const NOD_ON_M: f64 = 0.3;
const NOD_ROUND: f64 = 0.5;
/// It does not nod for floor it would see flatter than this (rad).
const GRAZES: f64 = -0.2;
/// So much of its way it has to have not looked at (m: a smaller hole it could
/// not tell), and it stands to look when that begins so near (m): at 1 m/s it
/// goes on 0.5 m before its nose is down and it knows. Faced away, it goes no
/// faster than this (m/s) instead: it turns as it goes.
const GAP_M: f64 = 0.15;
const STAND_M: f64 = 1.0;
const TURN_MPS: f64 = 0.1;
/// It goes slowly for that if nobody walks into it so soon (s).
const SLOWED_S: f64 = 2.0;
/// With no way to go on it goes up to so far out of people's way (m), if they
/// would walk into it so soon (s).
const ASIDE_M: f64 = 2.4;
const ASIDE_S: f64 = 4.0;
/// What that costs besides the risk: a metre, and a step close by a drop.
const STEP_COST: f64 = 0.02;
const EDGE_COST: f64 = 0.05;
/// So much more a step costs for each that it comes later.
const LATER_COST: f64 = 0.2;
/// So near its goal it is there (m), as the ROS 2 node has it.
const THERE_M: f64 = 0.25;
/// The lowest beams ahead are those this near its heading (the cosine).
const LOW_COS: f64 = 0.87;
/// The planner's cells (m).
const CELL_M: f64 = 0.2;
/// How high over the ground a robot's body frame may be (m).
const BODY_HEIGHT_M: (f64, f64) = (0.05, 0.8);

/// What risk costs (s), and how much better a new plan is than the last (s).
const RISK_S: f64 = 50.0;
const GAIN_S: f64 = 1.0;
/// How far ahead to look at people when all of it is too much (s).
const SOON_S: f64 = 5.0;

const PLANNER: TerrainSpaceTimeAstar = TerrainSpaceTimeAstar {
    wait_s: 0.5,
    time_bucket_s: 0.25,
    heuristic_weight: 1.2,
    // A plan that is late is worse than one a little longer.
    max_expansions: 20_000,
    fallback_risk_weight_s: RISK_S,
    true_distance: true,
};

/// The way: a safe one, else one safe on a narrower forecast (left in
/// `problem`), else the least risky; too much to look at, the same with
/// people for the next few seconds only.
fn search(problem: &mut TimedTerrainProblem) -> Result<TimedTerrainPath, ForesightError> {
    let strict = TerrainSpaceTimeAstar {
        fallback_risk_weight_s: 0.0,
        max_expansions: 7_500,
        ..PLANNER
    };
    let safe = strict.plan(problem);
    if safe.is_ok() {
        return safe;
    }
    let mut people = (*problem.forecast).clone();
    for a in &mut people.agents {
        a.sigma0_m = a.sigma0_m.min(0.1);
        a.sigma_growth_mps = a.sigma_growth_mps.min(0.1);
    }
    problem.forecast = Arc::new(people.clone());
    let found = strict
        .plan(problem)
        .or_else(|_| PLANNER.plan_least_risk(problem, RISK_S));
    if found.is_ok() {
        return found;
    }
    let until = problem.start_t_s + SOON_S;
    for m in people.agents.iter_mut().flat_map(|a| &mut a.modes) {
        m.states.retain(|s| s.t_s <= until);
        if let Some(last) = m.states.last().copied() {
            m.states.push(TimedState {
                t_s: until,
                position_m: last.position_m + DVec3::Z * 1e6,
                velocity_mps: DVec3::ZERO,
            });
        }
    }
    problem.forecast = Arc::new(people);
    PLANNER.plan(problem)
}

/// Whether the last plan still goes where it is to go.
fn kept_there(kept: &TimedTerrainPath, problem: &TimedTerrainProblem) -> bool {
    let near = |e: &DVec3| e.truncate().distance(problem.goal_m) <= problem.field.resolution_m();
    kept.points.last().is_some_and(near)
}

/// What it does about being lost.
#[derive(Default)]
struct Astray {
    guesses: Guesses,
    /// Where it last was said to be.
    said: Option<Stand>,
    /// Where it was before it was lost, till it has gone on from there: it
    /// may have been people who hid what is there.
    own: Option<Stand>,
    went: f64,
    /// Since when it is, and since when it was to go somewhere.
    since: f64,
    /// When it last found itself.
    sure_at: f64,
    asked: Option<[f64; 2]>,
    /// Where it goes to look, from which of its guesses, and since when.
    to: Option<(DVec2, f64)>,
}

/// So long it stands and looks before it goes to look elsewhere, and so long
/// it does that before it gives up (s); how fast (m/s).
const STANDS_S: f64 = 1.0;
const LOOKS_S: f64 = 30.0;
const LOOKS_MPS: f64 = 0.6;

pub(crate) struct Climb {
    origin: DVec2,
    res: f64,
    size: [usize; 2],
    top: Vec<f64>,
    /// The same, NaN where it was never seen.
    known: Vec<f64>,
    /// The ground as walked, steps as slopes.
    walked: HeightField,
    /// The same for the robot's middle, [`NOT_THERE_M`] where it cannot be.
    field: Arc<HeightField>,
    /// That without what the drops leave no room for, and with [`ROOM_M`] more
    /// round them; the one of them it plans on, and how many drops there were.
    tight: Arc<HeightField>,
    wide: Arc<HeightField>,
    open: Arc<HeightField>,
    close: bool,
    drops: Drops,
    gone: Vec<DVec2>,
    looked: bool,
    /// Whether a drop was seen on its way since it was planned.
    cut: bool,
    /// How far it can put its nose down to look (rad; 0: it cannot), since
    /// when it does, and where and when it last did.
    pub(crate) nods: f64,
    nodding: Option<f64>,
    /// Where it last did, for floor which way, and till when.
    nodded: (DVec2, f64, f64),
    faces: f64,
    /// Where its lidar is, and how low it sees ahead when it does not (rad).
    eye: DVec3,
    low: f64,
    radius: f64,
    last: TimedTerrainPath,
    /// Its walls, to find its place by.
    walls: Option<Walls>,
    /// Where the lidar is on the body.
    lidar: DVec3,
    /// What should be empty air, whether too much is in it, and where to
    /// look for the robot then.
    air: Air,
    /// Whether the map says what of it was never seen.
    part: bool,
    watch: Watch,
    stands: Vec<DVec3>,
    astray: Astray,
    /// How high the body was over the ground when it last was not lost (m).
    body: f64,
}

impl Climb {
    /// From FILE's text, for a robot of `radius` (m) with its lidar at
    /// `lidar` on the body.
    pub(crate) fn new(text: &str, radius: f64, lidar: DVec3) -> Result<Self, String> {
        let tops = HeightField::from_text(text).map_err(|e| e.to_string())?;
        let origin = text.lines().find_map(|l| l.strip_prefix("# origin:"));
        let origin: Vec<f64> = origin
            .unwrap_or("0 0")
            .split_whitespace()
            .map(|v| v.parse().map_err(|_| format!("origin: {v}")))
            .collect::<Result<_, _>>()?;
        let &[x, y] = &origin[..] else {
            return Err("# origin: X Y".into());
        };
        let (nx, ny) = tops.dims();
        let mut climb = Self {
            origin: DVec2::new(x, y),
            res: tops.resolution_m(),
            size: [nx, ny],
            top: (0..nx * ny)
                .map(|k| tops.node_height(k % nx, k / nx))
                .collect(),
            known: Vec::new(),
            astray: Astray::default(),
            walked: tops.clone(),
            field: Arc::new(tops.clone()),
            tight: Arc::new(tops.clone()),
            wide: Arc::new(tops.clone()),
            open: Arc::new(tops),
            close: false,
            drops: Drops::new((DVec2::ZERO, 1.0, [0, 0]), &[], |_| false),
            gone: Vec::new(),
            looked: false,
            cut: false,
            nods: 0.0,
            nodding: None,
            nodded: (DVec2::INFINITY, 0.0, f64::NEG_INFINITY),
            faces: 0.0,
            eye: DVec3::ZERO,
            low: 0.0,
            radius,
            last: TimedTerrainPath::default(),
            walls: None,
            lidar,
            air: Air::new(DVec2::ZERO, 1.0, [0, 0], &[]),
            watch: Watch::default(),
            part: false,
            stands: Vec::new(),
            body: 0.3,
        };
        // To plan, what was never seen is a wall; to tell whether it is lost,
        // it may be anything, there and beyond the map.
        let unseen = text.lines().find_map(|l| l.strip_prefix("# unseen:"));
        let unseen: Option<f64> = unseen.and_then(|v| v.trim().parse().ok());
        climb.part = unseen.is_some();
        let known = |z: &f64| match unseen {
            Some(u) if *z > u - 0.01 => f64::NAN,
            _ => *z,
        };
        let known: Vec<f64> = climb.top.iter().map(known).collect();
        climb.air = Air::new(climb.origin, climb.res, climb.size, &known);
        climb.known = known;
        let first = climb.origin + climb.res / 2.0;
        let walked = HeightField::from_fn(first, climb.res, nx, ny, |p| climb.walk(p));
        let across = |n: usize| (n as f64 * climb.res / CELL_M).round() as usize;
        let field = HeightField::from_fn(
            climb.origin + CELL_M / 2.0,
            CELL_M,
            across(nx),
            across(ny),
            |p| climb.stand(p).unwrap_or(NOT_THERE_M),
        );
        climb.walked = walked.map_err(|e| e.to_string())?;
        climb.field = Arc::new(field.map_err(|e| e.to_string())?);
        climb.tight = climb.field.clone();
        climb.wide = climb.field.clone();
        climb.open = climb.field.clone();
        let may = |p: DVec2| {
            let mut round = (0..9).map(|k| DVec2::new(f64::from(k % 3), f64::from(k / 3)));
            round.any(|d| climb.free(p + (d - 1.0) * 0.3))
        };
        let grid = (climb.origin, climb.res, climb.size);
        climb.drops = Drops::new(grid, &climb.known, may);
        let cells = (0..nx * ny).map(|k| ([(k % nx) as i32, (k / nx) as i32], climb.top[k]));
        let faces = from_text(text, climb.origin, climb.res);
        let faces = faces.unwrap_or_else(|| of_tops(&cells.collect(), climb.res));
        climb.walls = Walls::new(&faces, climb.res);
        let n = every(climb.res);
        let at = |k: usize| {
            climb.origin + (DVec2::new((k % nx) as f64, (k / nx) as f64) + 0.5) * climb.res
        };
        climb.stands = (0..nx * ny)
            .filter(|k| k % nx % n == n / 2 && k / nx % n == n / 2)
            .filter_map(|k| Some(at(k).extend(climb.stand(at(k))?)))
            .collect();
        Ok(climb)
    }

    /// Where the robot is, told that it is at `o` facing `yaw`, from a
    /// frame's `points` at `t` on the walls. When it is lost ([`Self::lost`]),
    /// from all over the map.
    pub(crate) fn place(&mut self, v: &serde_json::Value, o: DVec3, yaw: f64, t: f64) -> Stand {
        let told = (o, yaw);
        let at = self.find(v, told, t);
        if !same(&at, &told, 0.5, 0.35) {
            self.astray.to = None;
            self.drops.moved(told, at);
        }
        self.drops.lost(self.lost(), t);
        self.astray.guesses.put(told, at);
        self.astray.said = Some(at);
        at
    }

    fn find(&mut self, v: &serde_json::Value, told: Stand, t: f64) -> Stand {
        let (o, yaw) = told;
        let (seen, _) = self.on_ground(v, o, yaw);
        let at = self.onto_walls(&seen, (o, yaw));
        let (o, yaw) = at;
        let (pts, body) = self.on_ground(v, o, yaw);
        let n = |p: &serde_json::Value, k: usize| p[k].as_f64().unwrap_or(f64::NAN);
        let points = v["points"].as_array().into_iter().flatten();
        let all: Vec<DVec3> = points
            .map(|p| DVec3::new(n(p, 0), n(p, 1), n(p, 2) + self.body))
            .filter(|p| p.is_finite())
            .collect();
        // Off a map that is whole is as good as in the air.
        let on = pts.len() as f64 / all.len().max(1) as f64;
        let eye = self.lidar + DVec3::Z * self.body;
        let here = (o.truncate().extend(self.walk(o.truncate())), yaw);
        let (air, on_it) = self.air.shares(pts.iter().copied());
        let shares = Shares {
            // Where next to nothing was ever seen it cannot have come to.
            air: if self.part && on * on_it < 0.1 {
                1.0
            } else if self.part {
                on * air
            } else {
                1.0 - on + on * air
            },
            through: self.air.through(from(here, eye), &pts),
        };
        let was = self.watch.lost;
        let lost = self.watch.see(shares, all.len(), t, &WHOLE);
        if !lost {
            if shares.few(&WHOLE) {
                self.body += 0.1 * (body - self.body);
            }
            return at;
        }
        if !was {
            self.astray = Astray {
                own: Some(at),
                since: t,
                ..Astray::default()
            };
        } else if let (Some(own), Some(said)) = (self.astray.own, self.astray.said) {
            self.astray.went += said.0.truncate().distance(o.truncate());
            let own = carried(own, said, told);
            self.astray.own = (self.astray.went < 0.5).then_some(own);
        }
        // It may be back already, and only has to stay so.
        if shares.few(&WHOLE) && self.watch.sure && t - self.astray.sure_at < 1.0 {
            return at;
        }
        self.watch.sure = false;
        if all.len() < FEWEST {
            return at;
        }
        let mut guesses = std::mem::take(&mut self.astray.guesses);
        let fit = |(o, yaw): Stand| {
            let seen: Vec<DVec3> = all.iter().map(|p| from((o, yaw), *p)).collect();
            let (q, yaw) = self.onto_walls(&seen, (o, yaw));
            (q.truncate().extend(self.walk(q.truncate())), yaw)
        };
        let weighed = |at: Stand| weigh(&self.air, (eye, &all), fit(at), &WHOLE);
        let own = self.astray.own.map(weighed);
        let right = own.filter(|w| w.1.few(&WHOLE));
        let own = own.map(|w| w.2);
        let found = guesses.see(
            told,
            &WHOLE,
            || {
                let likely = likely(&self.air, &all, &self.stands).into_iter();
                own.into_iter().chain(likely.map(&fit)).collect()
            },
            |at| {
                let (score, shares, at) = weighed(at);
                (score, shares.few(&WHOLE), at)
            },
        );
        let right = right.filter(|w| guesses.none_beats(w.0)).map(|w| w.2);
        let found = right.or(found);
        self.watch.sure = found.is_some();
        self.astray.sure_at = t;
        // Till that is clear, where it is most likely.
        let at = found.or_else(|| guesses.led(own));
        self.astray.guesses = guesses;
        at.map_or(told, |(q, yaw)| (q.truncate().extend(o.z), yaw))
    }

    /// Lost and to go somewhere at `t`, from `at`: where to go first, to see
    /// where it is. `None` if it had better give up.
    pub(crate) fn seek(&mut self, (o, yaw): Stand, t: f64) -> Option<DVec3> {
        let asked = self.astray.asked.filter(|a| t - a[1] < 2.0);
        let first = asked.map_or(t, |a| a[0]);
        self.astray.asked = Some([first, t]);
        if self.watch.sure || t - self.astray.since < STANDS_S || t - first > LOOKS_S {
            return None;
        }
        let others = self.astray.guesses.others(&WHOLE);
        let o = o.truncate();
        let to = self.astray.to.filter(|(to, till)| {
            // As long as it takes, and it has not taken itself for elsewhere.
            to.distance(o) > 0.3 && t < *till
        });
        if to.is_none() && !others.is_empty() {
            let led = (o.extend(0.0), yaw);
            let known = |p: DVec2| self.cell(p).map(|k| self.known[k]);
            let gone = |p: DVec2| self.gone.iter().any(|g| g.distance(p) < self.clear());
            let stand = |p: DVec2| self.stand(p).filter(|_| !gone(p));
            // Where it can walk wherever it is; else in the likeliest places.
            let walks = [others.len(), 2, 0].into_iter();
            let to = walks
                .filter_map(|n| seek(led, &others, n, &stand, &known))
                .next();
            self.astray.to = to.map(|to| (to, t + 2.0 + 2.0 * to.distance(o) / LOOKS_MPS));
        } else {
            self.astray.to = to;
        }
        // With nowhere to go it stands: whoever hides what is there goes on.
        Some(self.astray.to.map_or(o, |(to, _)| to).extend(0.0))
    }

    /// Lost, where it may be: first the place it takes for its own, then
    /// those that look like it.
    pub(crate) fn may_be(&self) -> Vec<Stand> {
        let others = self.astray.guesses.others(&WHOLE);
        self.astray.said.into_iter().chain(others).collect()
    }

    /// How fast it goes to look (m/s).
    pub(crate) fn looks_mps(speed: f64) -> f64 {
        speed.min(LOOKS_MPS)
    }

    /// Whether what it sees is not what is where it thinks it is.
    pub(crate) fn lost(&self) -> bool {
        self.watch.lost
    }

    /// From `o`, facing `yaw`, where the walls `pts` were seen on put it.
    fn onto_walls(&self, pts: &[DVec3], (o, yaw): Stand) -> Stand {
        let origin = self.origin.extend(0.0);
        let at = (o - origin).truncate();
        let eye = at + DVec2::from_angle(yaw).rotate(self.lidar.truncate());
        let pts: Vec<DVec3> = pts.iter().map(|p| *p - origin).collect();
        match self.walls.as_ref().and_then(|w| w.fit(&pts, at, eye)) {
            Some(by) => (o + by.truncate().extend(0.0), yaw + by.z),
            None => (o, yaw),
        }
    }

    /// How far from a drop's cells the robot's middle stays (m): its radius,
    /// and its feet are well within that.
    fn clear(&self) -> f64 {
        self.radius + 0.5 * self.res
    }

    /// Where it can be, `clear` (m) of the places with no floor.
    fn without(&self, gone: &[DVec2], clear: f64) -> Arc<HeightField> {
        let (nx, ny) = self.field.dims();
        let mut open: Vec<f64> = (0..nx * ny)
            .map(|k| self.field.node_height(k % nx, k / nx))
            .collect();
        let n = (clear / CELL_M).ceil() as i64;
        for g in gone {
            let c = ((*g - self.field.origin_m()) / CELL_M).round();
            for (j, i) in (-n..=n).flat_map(|j| (-n..=n).map(move |i| (j, i))) {
                let (i, j) = (c.x as i64 + i, c.y as i64 + j);
                if i < 0 || j < 0 || i >= nx as i64 || j >= ny as i64 {
                    continue;
                }
                let (i, j) = (i as usize, j as usize);
                if self.field.node_position(i, j).distance(*g) < clear {
                    open[j * nx + i] = NOT_THERE_M;
                }
            }
        }
        let of = |p| {
            self.field
                .nearest_node(p)
                .map_or(NOT_THERE_M, |(i, j)| open[j * nx + i])
        };
        let open = HeightField::from_fn(self.field.origin_m(), CELL_M, nx, ny, of);
        open.map_or_else(|_| self.field.clone(), Arc::new)
    }

    /// Whether a way leads from `from` to `to` on `on`: squares between nodes it
    /// can stand on at all four corners, side by side. The planner takes no less.
    fn leads(on: &HeightField, from: DVec2, to: DVec2) -> bool {
        let (nx, ny) = on.dims();
        let (Some(from), Some(to)) = (on.nearest_node(from), on.nearest_node(to)) else {
            return false;
        };
        let free = |i: usize, j: usize| on.node_height(i, j) < NOT_THERE_M;
        let square = |(i, j): (usize, usize)| {
            i + 1 < nx
                && j + 1 < ny
                && free(i, j)
                && free(i + 1, j)
                && free(i, j + 1)
                && free(i + 1, j + 1)
        };
        // Those with the node at a corner.
        let round = |(i, j): (usize, usize)| {
            let (left, down) = (i.wrapping_sub(1), j.wrapping_sub(1));
            [(i, j), (left, j), (i, down), (left, down)]
        };
        let ends = round(to);
        let mut been = vec![false; nx * ny];
        let mut todo: Vec<(usize, usize)> = round(from).into();
        while let Some((i, j)) = todo.pop() {
            if i >= nx || j >= ny || been[j * nx + i] || !square((i, j)) {
                continue;
            }
            if ends.contains(&(i, j)) {
                return true;
            }
            been[j * nx + i] = true;
            let (left, down) = (i.wrapping_sub(1), j.wrapping_sub(1));
            todo.extend([(left, j), (i + 1, j), (i, down), (i, j + 1)]);
        }
        false
    }

    /// Told where it is, a frame's `points` at `t`: looks for the floor. The
    /// places where there is none, of those the map has one at.
    pub(crate) fn look(&mut self, v: &serde_json::Value, (o, yaw): Stand, t: f64) -> &[DVec2] {
        let (pts, body) = self.on_ground(v, o, yaw);
        let here = o.truncate().extend(self.walk(o.truncate()));
        let eye = from((here, yaw), self.lidar + DVec3::Z * body);
        // It stands there, and where it is first put it is not by a hole.
        let round = if self.looked { self.radius } else { FIRST_M };
        self.drops.found(o.truncate(), round, t, true);
        self.looked = true;
        self.drops.see(eye, &pts, t);
        self.eye = eye;
        self.faces = yaw;
        if self.nods > 0.0 && self.nodding.is_none() && t > self.nodded.2 + 0.5 {
            let on = DVec2::from_angle(yaw);
            let ahead = pts.iter().map(|p| *p - eye).filter_map(|d| {
                let far = d.truncate().length();
                (far > 0.5 && d.truncate().dot(on) > LOW_COS * far).then(|| d.z.atan2(far))
            });
            let mut ahead: Vec<f64> = ahead.collect();
            if ahead.len() > 5 {
                self.low = *ahead.select_nth_unstable_by(4, f64::total_cmp).1;
            }
        }
        let gone: Vec<DVec2> = self.drops.cells(o.truncate());
        if gone != self.gone {
            self.tight = self.without(&gone, self.clear());
            self.wide = self.without(&gone, self.clear() + ROOM_M);
            self.open = self.tight.clone();
            self.gone = gone;
            let on = self.last.points.iter().zip(&self.last.times_s);
            let mut on = on.filter(|(_, s)| **s > t && **s < t + CUT_S);
            self.cut |= on.any(|(p, _)| !self.free(p.truncate()));
        }
        &self.gone
    }

    /// Whether it needs another way, without waiting to be asked.
    pub(crate) fn cut(&self) -> bool {
        self.cut
    }

    fn cell(&self, p: DVec2) -> Option<usize> {
        let q = ((p - self.origin) / self.res).floor();
        let [nx, ny] = self.size;
        (q.x >= 0.0 && q.y >= 0.0 && q.x < nx as f64 && q.y < ny as f64)
            .then(|| q.y as usize * nx + q.x as usize)
    }

    fn top(&self, p: DVec2) -> Option<f64> {
        self.cell(p).map(|k| self.top[k])
    }

    /// The cells' middles within `r` of `p`, from it, and their tops.
    fn round(&self, p: DVec2, r: f64) -> impl Iterator<Item = (DVec2, Option<f64>)> + '_ {
        let n = (r / self.res).ceil() as i64 + 1;
        let c = ((p - self.origin) / self.res).floor();
        (-n..=n)
            .flat_map(move |j| (-n..=n).map(move |i| DVec2::new(i as f64, j as f64)))
            .map(move |d| self.origin + (c + d + 0.5) * self.res)
            .filter(move |q| q.distance(p) <= r)
            .map(move |q| (q - p, self.top(q)))
    }

    /// The ground at `p`: the tops round it no more than a step off its own.
    fn walk(&self, p: DVec2) -> f64 {
        let own = self.top(p).unwrap_or(0.0);
        let (mut sum, mut n) = (own, 1.0);
        for (_, top) in self.round(p, 0.3) {
            if let Some(z) = top.filter(|z| (z - own).abs() <= 0.35) {
                (sum, n) = (sum + z, n + 1.0);
            }
        }
        sum / n
    }

    /// How high the ground is under the robot at `p`; `None` where it
    /// cannot stand.
    fn stand(&self, p: DVec2) -> Option<f64> {
        let mut under = Vec::new();
        for (d, top) in self.round(p, self.radius + self.res / 2.0) {
            under.push((d, top?));
        }
        // The plane nearest to them (least squares).
        let n = under.len() as f64;
        let mid = under.iter().map(|u| u.0).sum::<DVec2>() / n;
        let z = under.iter().map(|u| u.1).sum::<f64>() / n;
        let (mut xx, mut xy, mut yy, mut dz) = (0.0, 0.0, 0.0, DVec2::ZERO);
        for (d, top) in &under {
            let d = *d - mid;
            (xx, xy, yy) = (xx + d.x * d.x, xy + d.x * d.y, yy + d.y * d.y);
            dz += d * (top - z);
        }
        let det = xx * yy - xy * xy;
        if det <= 0.0 {
            return None;
        }
        let slope = DVec2::new(yy * dz.x - xy * dz.y, xx * dz.y - xy * dz.x) / det;
        let rough = under
            .iter()
            .any(|(d, top)| (top - z - slope.dot(*d - mid)).abs() > ROUGH_M);
        (slope.length() <= STEEP && !rough).then(|| z - slope.dot(mid))
    }

    /// A frame's `points` (the robot's frame, held level) on the map, those
    /// off it left out, and how high the body is over the ground.
    fn on_ground(&self, v: &serde_json::Value, o: DVec3, yaw: f64) -> (Vec<DVec3>, f64) {
        let on = DVec2::from_angle(yaw);
        let n = |p: &serde_json::Value, k: usize| p[k].as_f64().unwrap_or(f64::NAN);
        let mut pts: Vec<(DVec3, f64)> = Vec::new();
        for p in v["points"].as_array().into_iter().flatten() {
            let at = o.truncate() + on.rotate(DVec2::new(n(p, 0), n(p, 1)));
            if let Some(top) = self.top(at).filter(|_| !n(p, 2).is_nan()) {
                pts.push((at.extend(n(p, 2)), top));
            }
        }
        // The body's height that puts the most points on the ground.
        let here = self.walk(o.truncate());
        let steps = ((BODY_HEIGHT_M.1 - BODY_HEIGHT_M.0) / 0.02) as i32;
        let body = (0..=steps)
            .map(|k| here + BODY_HEIGHT_M.0 + 0.02 * f64::from(k))
            .map(|z| {
                let on = |q: &&(DVec3, f64)| (q.0.z + z - q.1).abs() < 0.04;
                let n = pts.iter().filter(on).count();
                // About as high as ever, unless much speaks for another height.
                let same = (z - here - self.body).abs() < 0.1;
                (if same { 2 * n } else { n }, z)
            })
            // Of as many, the first: `max_by_key` gives the last.
            .rev()
            .max_by_key(|b| b.0)
            .map_or(here, |b| b.1);
        let raised = pts.into_iter().map(|(p, _)| p + DVec3::Z * body);
        (raised.collect(), body - here)
    }

    /// The same, but for those of the building.
    pub(crate) fn off_ground(&self, v: &serde_json::Value, o: DVec3, yaw: f64) -> Vec<DVec3> {
        let (pts, _) = self.on_ground(v, o, yaw);
        pts.into_iter()
            .filter(|p| {
                let q = p.truncate();
                let round = self.round(q, 1.5 * self.res);
                let top = round.filter_map(|r| r.1).fold(f64::MIN, f64::max);
                let near = self.round(q, 0.5).filter_map(|r| r.1);
                let floor = near.fold(f64::INFINITY, f64::min);
                // No one is in a wall, or on it.
                top < floor + WALL_M && p.z > top + 0.15 && p.z < self.walk(q) + 2.2
            })
            .collect()
    }

    /// People as upright bodies on the ground, as the planner asks for them:
    /// the robot's middle is on the ground to it, so they are its radius lower.
    fn standing(&self, mut set: ForecastSet) -> ForecastSet {
        let ground = |p: DVec3| self.walk(p.truncate());
        for a in &mut set.agents {
            a.half_height_m = TALL_M / 2.0 - BODY_M;
            for m in &mut a.modes {
                m.states.truncate(1);
                for s in &mut m.states {
                    s.position_m.z = ground(s.position_m) + TALL_M / 2.0;
                    s.velocity_mps.z = 0.0;
                }
            }
        }
        let mut set = forecast_on_ground(&set, &self.walked, 0.25);
        for a in &mut set.agents {
            for s in a.modes.iter_mut().flat_map(|m| &mut m.states) {
                s.position_m.z -= self.radius;
            }
        }
        set
    }

    /// Whether the robot can stand at `p`, by the planner's cells.
    fn free(&self, p: DVec2) -> bool {
        let at = self.open.nearest_node(p);
        at.is_some_and(|(i, j)| self.open.node_height(i, j) < NOT_THERE_M)
    }

    /// `p`, or the nearest place within 1 m where the robot can stand.
    fn near(&self, p: DVec2) -> DVec2 {
        let (nx, ny) = self.open.dims();
        let free = |q: DVec2| self.free(q);
        if free(p) {
            return p;
        }
        (0..nx * ny)
            .map(|k| self.field.node_position(k % nx, k / nx))
            .filter(|q| q.distance(p) <= 1.0 && free(*q))
            .min_by(|a, b| a.distance(p).total_cmp(&b.distance(p)))
            .unwrap_or(p)
    }

    /// How much of its speed `way` may be walked at from `at` (s) on: it goes
    /// slowly onto floor it has not seen.
    fn pace(&self, way: &TimedTerrainPath, at: f64) -> f64 {
        let place = |s: f64| way.position_at(s.min(way.end_t_s())).map(DVec3::truncate);
        let Some(here) = place(at) else {
            return 1.0;
        };
        let speed = place(at + 0.1).map_or(0.0, |q| q.distance(here) / 0.1);
        let ahead = (1..=20).filter_map(|k| place(at + 0.1 * f64::from(k)));
        let mut near = ahead.take_while(|q| q.distance(here) < AHEAD_M);
        if speed > UNSEEN_MPS && near.any(|q| !self.drops.known(q)) {
            UNSEEN_MPS / speed
        } else {
            1.0
        }
    }

    /// Whether to put its nose down at `here`, as it walks on along `way`: there
    /// is floor to step on that it has not looked at, and so it would. And how
    /// fast it may go meanwhile (m/s).
    fn nods(&mut self, way: &TimedTerrainPath, here: DVec2, t: f64) -> (bool, f64) {
        let low = self.low - self.nods + 0.03;
        let ahead: Vec<DVec2> = (1..=30)
            .filter_map(|k| way.position_at((t + 0.1 * f64::from(k)).min(way.end_t_s())))
            .map(|p| p.truncate())
            .filter(|q| (NOD_M.0..NOD_M.1).contains(&q.distance(here)))
            .collect();
        let unseen = |q: &DVec2| {
            let d = self.walk(*q) - self.eye.z;
            let down = d.atan2(q.distance(self.eye.truncate()));
            !self.drops.plain(*q) && (low..GRAZES).contains(&down)
        };
        // A stretch of it: no hole as small as the gaps between beams.
        let mut from: Option<DVec2> = None;
        let gap = ahead.iter().find_map(|q| {
            from = unseen(q).then(|| from.unwrap_or(*q));
            from.filter(|a| a.distance(*q) > GAP_M)
        });
        // How far round from where it faces, or faced, that is.
        let round = |q: DVec2, from: f64| DVec2::from_angle(from).angle_to(q - here).abs();
        let on = gap.filter(|q| match self.nodding {
            Some(since) => t - since < NOD_S,
            None => here.distance(self.nodded.0) > NOD_ON_M || round(*q, self.nodded.1) > NOD_ROUND,
        });
        if on.is_some() {
            self.nodding.get_or_insert(t);
        } else if self.nodding.take().is_some() {
            self.nodded = (here, self.faces, t);
        }
        // Nose up, as at the head of stairs, it may not see it nodding either.
        let dark = |q: &DVec2| q.distance(here) < STAND_M && !self.drops.known(*q);
        let most = match on.filter(|q| q.distance(here) < STAND_M) {
            Some(q) if round(q, self.faces) > NOD_ROUND => TURN_MPS,
            Some(_) => 0.0,
            None if ahead.iter().any(dark) => UNSEEN_MPS,
            None => f64::INFINITY,
        };
        (on.is_some(), most)
    }

    /// `way` from `t` on, every 0.1 s: at up to `most` (m/s), and if `careful`
    /// slowly onto floor it has not seen.
    fn timed(
        &self,
        way: &TimedTerrainPath,
        (t, steps): (f64, i32),
        most: f64,
        careful: bool,
    ) -> Vec<[f64; 3]> {
        let end = way.end_t_s();
        let mut at = t;
        let mut points: Vec<[f64; 3]> = Vec::new();
        for k in 0..=steps {
            if let Some(q) = way.position_at(at.min(end)) {
                points.push([t + 0.1 * f64::from(k), q.x, q.y]);
                let on = way.position_at((at + 0.1).min(end));
                let speed = on.map_or(0.0, |n| n.truncate().distance(q.truncate()) / 0.1);
                at += 0.1
                    * if speed > most {
                        most / speed
                    } else if careful {
                        self.pace(way, at)
                    } else {
                        1.0
                    };
            }
        }
        points
    }

    /// `way` at up to `most` (m/s), as there is floor on it that it has not
    /// seen, if nobody walks into it so; else no faster than onto any such floor;
    /// and if someone would all the same, as it was planned, to get out of their
    /// way: a plan that is slowed down gets there too late for that.
    fn unhurt(
        &self,
        way: &TimedTerrainPath,
        over: (f64, i32),
        most: f64,
        problem: &TimedTerrainProblem,
    ) -> Vec<[f64; 3]> {
        let risk = |points: &[[f64; 3]]| {
            let soon = points.iter().take_while(|p| p[0] < over.0 + SLOWED_S);
            soon.map(|p| {
                let at = DVec2::new(p[1], p[2]);
                let at = at.extend(self.walk(at));
                problem
                    .forecast
                    .collision_probability(at, self.radius, p[0])
            })
            .fold(0.0, f64::max)
        };
        let mut best = (f64::INFINITY, Vec::new());
        for most in [most, UNSEEN_MPS.max(most), f64::INFINITY] {
            let points = self.timed(way, over, most, false);
            let risk = risk(&points);
            if risk < problem.risk_threshold {
                return points;
            }
            // The slowest as good as any.
            if risk + 0.02 < best.0 {
                best = (risk, points);
            }
        }
        best.1
    }

    /// Whether a drop leaves no room at `goal`, where there was some.
    fn taken(&self, goal: DVec2) -> bool {
        let off = |on: &HeightField| {
            let (nx, ny) = on.dims();
            (0..nx * ny)
                .filter(|k| on.node_height(k % nx, k / nx) < NOT_THERE_M)
                .map(|k| on.node_position(k % nx, k / nx).distance(goal))
                .fold(f64::INFINITY, f64::min)
        };
        !self.gone.is_empty() && off(&self.open) > off(&self.field).max(THERE_M)
    }

    /// With no way to go on, out of the way of whoever would walk into it where
    /// it stands at `here`: of all it can do for [`ASIDE_S`], cell by cell over
    /// floor that it has seen, what they least walk into. Empty if nobody would.
    fn aside(
        &self,
        here: DVec2,
        (t, speed): (f64, f64),
        problem: &TimedTerrainProblem,
    ) -> Vec<[f64; 3]> {
        // A step is to one of the cells round it.
        let step_s = CELL_M * std::f64::consts::SQRT_2 / speed.max(0.1);
        let steps = (ASIDE_S / step_s).ceil() as usize;
        let risk = |q: DVec2, k: usize| {
            let at = q.extend(self.walk(q));
            let when = t + step_s * k as f64;
            let on = &problem.forecast;
            on.collision_probability(at, self.radius, when)
        };
        if (0..=steps).all(|k| risk(here, k) < problem.risk_threshold) {
            return Vec::new();
        }
        let n = (ASIDE_M / CELL_M) as i32;
        let side = 2 * n + 1;
        let place = |c: usize| {
            let c = c as i32;
            here + DVec2::new(f64::from(c % side - n), f64::from(c / side - n)) * CELL_M
        };
        let all = (side * side) as usize;
        let start = all / 2;
        // Where it may stand, and what that costs: near a drop something.
        let stands: Vec<Option<f64>> = (0..all)
            .map(|c| {
                let q = place(c);
                let on = self.free(q) && self.drops.known(q);
                let roomy = self.wide.nearest_node(q);
                let roomy = roomy.is_some_and(|(i, j)| self.wide.node_height(i, j) < NOT_THERE_M);
                (c == start || on).then_some(if roomy { 0.0 } else { EDGE_COST })
            })
            .collect();
        // To every cell, from which and at what cost, step by step.
        let mut cost = vec![f64::INFINITY; all];
        cost[start] = 0.0;
        let mut came: Vec<Vec<usize>> = Vec::new();
        for k in 1..=steps {
            let mut next = vec![f64::INFINITY; all];
            let mut from = vec![start; all];
            for c in 0..all {
                let Some(edge) = stands[c] else { continue };
                let q = place(c);
                let (x, y) = (c as i32 % side, c as i32 / side);
                for (dx, dy) in (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (dx, dy))) {
                    let (a, b) = (x + dx, y + dy);
                    if !(0..side).contains(&a) || !(0..side).contains(&b) {
                        continue;
                    }
                    let was = (b * side + a) as usize;
                    let far = place(was).distance(q);
                    let climbs = (self.walk(q) - self.walk(place(was))).abs();
                    // The sooner the better: put off, it would be each time anew.
                    let costs = cost[was] + STEP_COST * far * (1.0 + LATER_COST * k as f64);
                    if costs < next[c] && climbs <= STEEP * far + 0.02 {
                        (next[c], from[c]) = (costs, was);
                    }
                }
                if next[c] < f64::INFINITY {
                    next[c] += edge + risk(q, k);
                }
            }
            cost = next;
            came.push(from);
        }
        let mut c = (0..all)
            .min_by(|a, b| cost[*a].total_cmp(&cost[*b]))
            .unwrap_or(start);
        let mut way = vec![place(c)];
        for from in came.iter().rev() {
            c = from[c];
            way.push(place(c));
        }
        way.reverse();
        (0..=(ASIDE_S / 0.1) as usize)
            .map(|i| {
                let s = 0.1 * i as f64;
                let k = ((s / step_s) as usize).min(steps - 1);
                let q = way[k].lerp(way[k + 1], (s / step_s - k as f64).min(1.0));
                [t + s, q.x, q.y]
            })
            .collect()
    }

    /// Into `reply`, the way from `from` to `to` among `forecast` from `t` on,
    /// at up to `speed`: as `plan`, 3 s of it every 0.1 s, holding to the last
    /// one unless a new one is better; or with `whole` all of it as `path`.
    pub(crate) fn plan(
        &mut self,
        reply: &mut serde_json::Value,
        forecast: ForecastSet,
        (from, to): (DVec3, DVec3),
        (t, speed): (f64, f64),
        whole: bool,
    ) {
        let started = std::time::Instant::now();
        let ends = (from.truncate(), to.truncate());
        self.open = self.wide.clone();
        let mut near = (self.near(ends.0), self.near(ends.1));
        // Once it goes close by, it does so till it is past.
        self.close = self.close && !self.free(ends.0)
            || !Self::leads(&self.open, near.0, near.1)
            || self.taken(ends.1);
        if self.close {
            self.open = self.tight.clone();
            near = (self.near(ends.0), self.near(ends.1));
        }
        let forecast = Arc::new(self.standing(forecast));
        let mut problem = TimedTerrainProblem {
            field: self.open.clone(),
            forecast: forecast.clone(),
            start_m: near.0,
            start_t_s: t,
            goal_m: near.1,
            vehicle: TerrainVehicle {
                max_climb_rad: 35f64.to_radians(),
                max_descent_rad: 35f64.to_radians(),
                flat_speed_mps: speed,
                grade_decay: 1.0,
                ..TerrainVehicle::legged()
            },
            robot_radius_m: self.radius,
            risk_threshold: 0.05,
            max_duration_s: 60.0,
        };
        // It does not go to stand beside where it was to go, as if it were there.
        let taken = self.close && self.taken(ends.1);
        let blocked = "the goal is blocked: no floor there, where the map has some";
        let mut new = if taken {
            Err(ForesightError::NoSolution(blocked.to_owned()))
        } else {
            search(&mut problem)
        };
        if new.is_err() && !self.close && !taken {
            self.close = true;
            self.open = self.tight.clone();
            problem.field = self.open.clone();
            problem.forecast = forecast;
            problem.start_m = self.near(ends.0);
            problem.goal_m = self.near(ends.1);
            new = search(&mut problem);
        }
        let from = problem.start_m;
        let mut kept = TimedTerrainPath::default();
        let was = self.last.position_at(t).map(DVec3::truncate);
        if !whole && was.is_some_and(|q| q.distance(from) < 0.3) {
            kept.points.push(from.extend(self.walk(from)));
            kept.times_s.push(t);
            for (p, &s) in self.last.points.iter().zip(&self.last.times_s) {
                if s > t {
                    kept.points.push(*p);
                    kept.times_s.push(s);
                }
            }
        }
        // Not over a drop it has seen since.
        let mut rest = kept.points.iter().skip(1);
        let holds = self.gone.is_empty() || rest.all(|p| self.free(p.truncate()));
        let found = if !taken && holds && kept_there(&kept, &problem) {
            let cost = |way| TerrainSpaceTimeAstar::cost_s(&problem, way, RISK_S);
            match new {
                Ok(new) if cost(&new) + GAIN_S < cost(&kept) => Ok(new),
                _ => Ok(kept),
            }
        } else {
            new
        };
        let first = |a: &AgentForecast| a.modes.first()?.states.first().map(|s| s.position_m);
        let mut people = problem.forecast.agents.iter().filter_map(first);
        let alone = people.all(|p| p.truncate().distance(from) > ALONE_M);
        let name = if whole { "path" } else { "plan" };
        let (nod, most) = match &found {
            Ok(way) if !whole && self.nods > 0.0 => self.nods(way, from, t),
            _ => (false, f64::INFINITY),
        };
        if !whole && self.nods > 0.0 {
            reply["nod"] = serde_json::json!(if nod { self.nods } else { 0.0 });
        }
        match &found {
            Ok(way) => {
                let end = way.end_t_s();
                let steps = if whole {
                    ((end - t) / 0.1).ceil()
                } else {
                    30.0
                } as i32;
                let points = if most.is_finite() {
                    self.unhurt(way, (t, steps), most, &problem)
                } else {
                    self.timed(way, (t, steps), most, !whole && alone)
                };
                if !whole {
                    let risk = |p: &[f64; 3]| {
                        let at = DVec2::new(p[1], p[2]);
                        let at = at.extend(self.walk(at));
                        problem
                            .forecast
                            .collision_probability(at, self.radius, p[0])
                    };
                    reply["plan_risk"] =
                        serde_json::json!(points.iter().map(risk).fold(0.0, f64::max));
                }
                reply[name] = serde_json::json!(points);
            }
            Err(e) => {
                let aside = if whole {
                    Vec::new()
                } else {
                    self.aside(from, (t, speed), &problem)
                };
                reply[name] = serde_json::json!(aside);
                reply[format!("{name}_error")] = serde_json::json!(e.to_string());
            }
        }
        if !whole {
            self.last = found.unwrap_or_default();
            self.cut = false;
        }
        reply[format!("{name}_ms")] = serde_json::json!(started.elapsed().as_secs_f64() * 1e3);
    }
}
