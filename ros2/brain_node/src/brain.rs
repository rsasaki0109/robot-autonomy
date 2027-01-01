//! The brain (`examples/nav_brain.rs`), a process of its own: one JSON line
//! each way.

use crate::node::{lock, pose_msg, seconds, Map, Node, Seen, TF_WAIT};
use brain_node::follow::{padded, Point};
use brain_node::foresee::People;
use brain_node::Pose;
use r2r::builtin_interfaces::msg::Time;
use r2r::geometry_msgs::msg as geometry;
use r2r::nav_msgs::msg::Path;
use r2r::{log_error, log_info, log_warn};
use serde_json::Value;
use std::fmt::Write as _;
use std::io::{BufRead, BufReader, Error, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// The brain's process, fed from a thread until dropped.
pub struct Brain {
    process: Child,
    stop: Arc<AtomicBool>,
}

impl Brain {
    pub fn start(node: &Arc<Node>) -> Result<Self, Error> {
        let mut process = Command::new(&node.p.brain)
            .args(&node.p.brain_args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        lock(&node.state).map_sent = false;
        let (Some(input), Some(output)) = (process.stdin.take(), process.stdout.take()) else {
            return Err(Error::other("no pipes to the brain"));
        };
        let stop = Arc::new(AtomicBool::new(false));
        // BRAIN_FRAMES=FILE: everything sent to the brain, one JSON a line,
        // to replay it (`nav_brain < FILE`).
        let record = std::env::var_os("BRAIN_FRAMES").filter(|f| !f.is_empty());
        let mut thinking = Thinking {
            node: node.clone(),
            stop: stop.clone(),
            input,
            output: BufReader::new(output),
            record: record.map(std::fs::File::create).transpose()?,
            sent_goal: None,
            sent_footprint: None,
            last_scan: f64::NEG_INFINITY,
            waiting: None,
            last_plan: f64::NEG_INFINITY,
            last_pose: None,
            told_drops: Vec::new(),
            leans: false,
            tally: Tally::default(),
        };
        std::thread::Builder::new()
            .name("think".into())
            .spawn(move || {
                while !thinking.stop.load(SeqCst) {
                    match thinking.step() {
                        Ok(true) => {}
                        // A scan is there, its transform about to come.
                        Ok(false) if thinking.waiting.is_some() => {
                            std::thread::sleep(Duration::from_millis(5));
                        }
                        Ok(false) => thinking.node.scanned.wait(Duration::from_millis(50)),
                        Err(e) => {
                            if !thinking.stop.load(SeqCst) {
                                log_error!(&thinking.node.log, "the brain ended: {e}");
                            }
                            return;
                        }
                    }
                }
            })?;
        Ok(Self { process, stop })
    }
}

impl Drop for Brain {
    fn drop(&mut self) {
        self.stop.store(true, SeqCst);
        let _ = self.process.kill();
        let _ = self.process.wait();
    }
}

struct Thinking {
    node: Arc<Node>,
    stop: Arc<AtomicBool>,
    input: ChildStdin,
    output: BufReader<ChildStdout>,
    record: Option<std::fs::File>,
    sent_goal: Option<Vec<f64>>,
    sent_footprint: Option<Vec<[f64; 2]>>,
    last_scan: f64,
    /// Since when a scan has been waiting for its transform.
    waiting: Option<Instant>,
    last_plan: f64,
    /// Where the robot was at the last scan sent, and when.
    last_pose: Option<[f64; 3]>,
    /// Where it has said that the floor is missing.
    told_drops: Vec<[f64; 2]>,
    /// Whether the body was last told to put its nose down.
    leans: bool,
    tally: Tally,
}

/// What 200 answers were like, for the log.
#[derive(Default)]
struct Tally {
    lags: Vec<f64>,
    people: usize,
    plans: usize,
    risky: usize,
}

/// So near the robot a drop is worth a word (m), and so far from those told of.
const DROP_NEAR_M: f64 = 3.0;
const DROP_APART_M: f64 = 1.5;

/// The nearest of `drops` to the robot `at`, if near and not by one `told` of.
fn new_drop(drops: &[[f64; 2]], at: [f64; 2], told: &mut Vec<[f64; 2]>) -> Option<[f64; 2]> {
    let far = |a: &[f64; 2], b: &[f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let new = drops
        .iter()
        .filter(|d| far(d, &at) < DROP_NEAR_M && told.iter().all(|q| far(d, q) > DROP_APART_M));
    let new = *new.min_by(|a, b| far(a, &at).total_cmp(&far(b, &at)))?;
    told.push(new);
    Some(new)
}

/// A number as JSON has it (there is no infinity in it: null).
struct Json(f64);

impl std::fmt::Display for Json {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        if self.0.is_finite() {
            write!(f, "{}", self.0)
        } else {
            f.write_str("null")
        }
    }
}

/// The plan of a reply: its points, or none.
fn points(v: &Value) -> Vec<Point> {
    serde_json::from_value(v.clone()).unwrap_or_default()
}

impl Thinking {
    fn send(&mut self, line: &str) -> Result<(), Error> {
        self.input.write_all(line.as_bytes())?;
        self.input.write_all(b"\n")?;
        self.input.flush()?;
        if let Some(f) = &mut self.record {
            writeln!(f, "{line}")?;
        }
        Ok(())
    }

    fn send_map(&mut self, map: &Map) -> Result<(), Error> {
        let i = &map.info;
        let mut line = format!(
            r#"{{"map": {{"resolution": {}, "origin": [{}, {}], "width": {}, "height": {}, "runs": ["#,
            Json(f64::from(i.resolution)),
            Json(i.origin.position.x),
            Json(i.origin.position.y),
            i.width,
            i.height
        );
        for (k, (v, n)) in self.node.with_keepout(map).iter().enumerate() {
            let _ = write!(line, "{}[{v}, {n}]", if k > 0 { ", " } else { "" });
        }
        line.push_str("]}}");
        self.send(&line)
    }

    /// The outline to plan with: the footprint, wider the less sure AMCL is.
    fn outline(&self) -> Option<Vec<[f64; 2]>> {
        let st = lock(&self.node.state);
        let p = &self.node.p;
        let extra = (p.localisation_padding * st.loc_sigma).min(p.max_localisation_padding);
        let extra = (extra * 100.0).round() / 100.0;
        let outline = st.footprint.clone()?;
        Some(if extra > 0.0 {
            padded(&outline, extra)
        } else {
            outline
        })
    }

    /// Send the brain the latest scan, at most 10 a second, asking for a plan
    /// every `replan_s`, and take its answer; false with nothing new to send.
    fn step(&mut self) -> Result<bool, Error> {
        let node = self.node.clone();
        let (seen, goal, aim, map) = {
            let mut st = lock(&node.state);
            // With its heading: the plan ends where the outline can turn to it.
            let aim = st
                .goal
                .map(|g| g.into_iter().chain(st.goal_yaw).collect::<Vec<_>>());
            let map = st.map.clone().filter(|_| !st.map_sent);
            st.map_sent |= map.is_some();
            (st.seen.clone(), st.goal, aim, map)
        };
        if let Some(map) = map {
            self.send_map(&map)?;
        }
        if aim != self.sent_goal {
            self.send(&serde_json::json!({ "goal": aim }).to_string())?;
            self.sent_goal = aim;
            self.last_plan = f64::NEG_INFINITY;
        }
        let outline = self.outline();
        if outline != self.sent_footprint {
            let empty = Vec::new();
            let given = outline.as_ref().unwrap_or(&empty);
            self.send(&serde_json::json!({ "footprint": given }).to_string())?;
            self.sent_footprint.clone_from(&outline);
            self.last_plan = f64::NEG_INFINITY;
        }
        let Some(seen) = seen else {
            return Ok(false);
        };
        let stamp = seen.header().stamp.clone();
        let t = seconds(&stamp);
        if t - self.last_scan < 0.1 - 1e-6 {
            return Ok(false);
        }
        if !node.placed(&stamp) {
            let since = *self.waiting.get_or_insert_with(Instant::now);
            if since.elapsed() < TF_WAIT {
                return Ok(false);
            }
        }
        self.waiting = None;
        let Some(pose) = node.pose(Some(&stamp)) else {
            return Ok(false);
        };
        self.last_scan = t;
        let cloud = match &seen {
            Seen::Cloud(c) => match node.points(c) {
                Some(pts) => Some(pts),
                None => return Ok(false),
            },
            Seen::Scan(_) => None,
        };
        let (vx, vy) = self.velocity(t, pose);
        self.last_pose = Some([t, pose[0], pose[1]]);
        let (following, request) = {
            let mut st = lock(&node.state);
            (st.following, st.path_requests.pop_front())
        };
        let want_plan =
            goal.is_some() && !following && t - self.last_plan >= node.p.replan_s - 1e-6;
        let mut line = format!(
            r#"{{"t": {t}, "x": {}, "y": {}, "yaw": {}, "vx": {vx}, "vy": {vy}, "plan": {want_plan}"#,
            Json(pose[0]),
            Json(pose[1]),
            Json(pose[2])
        );
        if let Some(r) = &request {
            let _ = write!(
                line,
                r#", "path_to": [{}, {}]"#,
                Json(r.to[0]),
                Json(r.to[1])
            );
            if let Some([x, y]) = r.from {
                let _ = write!(line, r#", "path_from": [{}, {}]"#, Json(x), Json(y));
            }
        }
        if let Some(cap) = node.speed_cap(pose[0], pose[1]) {
            let _ = write!(line, r#", "max_speed": {}"#, Json(cap));
        }
        match (&seen, cloud) {
            (_, Some((pts, [ahead, left]))) => {
                let _ = write!(line, r#", "lean": [{ahead:.4}, {left:.4}], "points": ["#);
                for (k, p) in pts.iter().enumerate() {
                    let [x, y, z] = p.map(|v| Json((v * 1e3).round_ties_even() / 1e3));
                    let _ = write!(line, "{}[{x}, {y}, {z}]", if k > 0 { ", " } else { "" });
                }
            }
            (Seen::Scan(s), None) => {
                let (a0, da) = (f64::from(s.angle_min), f64::from(s.angle_increment));
                let reach = f64::from(s.range_max.min(f32::MAX));
                // Turned round or off the middle, it sees people elsewhere.
                let laser = node
                    .laser_on_robot(&s.header.frame_id)
                    .map_or(String::new(), |[x, y, yaw]| {
                        format!(r#", "laser": [{x}, {y}, {yaw}]"#)
                    });
                let _ = write!(
                    line,
                    r#"{laser}, "angle_min": {a0}, "angle_increment": {da}, "range_max": {reach}, "ranges": ["#
                );
                for (k, r) in s.ranges.iter().enumerate() {
                    let _ = write!(
                        line,
                        "{}{}",
                        if k > 0 { ", " } else { "" },
                        Json(f64::from(*r))
                    );
                }
            }
            (Seen::Cloud(_), None) => unreachable!("a cloud has points"),
        }
        line.push_str("]}");
        self.send(&line)?;
        self.publish_footprint(outline.as_ref().unwrap_or(&node.p.round), pose, &stamp);

        let mut answer = String::new();
        if self.output.read_line(&mut answer)? == 0 {
            return Err(Error::other("it closed its output"));
        }
        let mut reply: Value = serde_json::from_str(&answer)?;
        if let (true, Ok(here)) = (node.p.localise, serde_json::from_value(reply["at"].take())) {
            node.found_at(here, &stamp, reply["lost"] == true);
        }
        if let Ok(drops) = serde_json::from_value::<Vec<_>>(reply["drops"].take()) {
            if let Some([x, y]) = new_drop(&drops, [pose[0], pose[1]], &mut self.told_drops) {
                log_warn!(
                    &node.log,
                    "no floor at {x:.1}, {y:.1}, where the map has some: keeps off it"
                );
            }
        }
        self.publish_people(&reply["tracks"], &stamp);
        if node.p.foresee {
            let at = reply["tracks"].as_array().into_iter().flatten();
            let at = at.map(|q| [0, 1, 2, 3].map(|k| q[k].as_f64().unwrap_or(0.0)));
            let at = at.collect();
            lock(&node.state).people = Arc::new(People { seen: t, at });
        }
        self.count(&reply, t);
        if reply.get("plan").is_some() {
            let error = reply["plan_error"].as_str().map(str::to_owned);
            let mut st = lock(&node.state);
            // Say why planning failed, once until it changes.
            if error.is_some() && error != st.last_plan_error {
                log_warn!(
                    &node.log,
                    "no plan: {}",
                    error.as_deref().unwrap_or_default()
                );
            }
            if st.goal == goal {
                if error.is_none() {
                    st.plan_ok_at = node.clock.now();
                }
                st.last_plan_error = error;
            }
        }
        // Asked for, or as it has seen a hole in its way.
        if reply.get("plan").is_some() {
            self.last_plan = t;
            let plan = Arc::new(points(&reply["plan"]));
            let facing = serde_json::from_value(reply["facing"].take()).unwrap_or_default();
            {
                let mut st = lock(&node.state);
                if st.goal == goal && !st.following {
                    st.plan = plan.clone();
                    st.facing = Arc::new(facing);
                }
            }
            publish_path(&node, &plan, &stamp);
        }
        if let Some(nod) = reply["nod"].as_f64() {
            node.lean(nod);
            self.leans = nod > 0.0;
        } else if self.leans && goal.is_none() {
            // The goal went while it looked down.
            node.lean(0.0);
            self.leans = false;
        }
        if let Some(r) = request {
            let _ = r.done.send(reply); // unless it gave up waiting
        }
        Ok(true)
    }

    /// The robot's velocity in the map: `/odom`'s, or without it, from how
    /// the pose moved since the last scan sent.
    fn velocity(&self, t: f64, [x, y, yaw]: Pose) -> (f64, f64) {
        let ((ahead, left), at) = {
            let st = lock(&self.node.state);
            (st.twist, st.odom_at)
        };
        if at.is_some_and(|at| t - at <= 0.5) {
            let (s, c) = yaw.sin_cos();
            return (ahead * c - left * s, ahead * s + left * c);
        }
        let Some([then, px, py]) = self.last_pose else {
            return (0.0, 0.0);
        };
        let (vx, vy) = ((x - px) / (t - then), (y - py) / (t - then));
        // A jump in the pose (relocalised) is not a velocity.
        if vx.hypot(vy) > 2.0 * self.node.p.follow.max_speed {
            return (0.0, 0.0);
        }
        (vx, vy)
    }

    /// Every 200 answers, how they were: how old the scan was once the brain
    /// had answered, the people in it, and the plans that accept risk (the
    /// least-risk fallback's).
    fn count(&mut self, reply: &Value, t: f64) {
        let tally = &mut self.tally;
        tally.lags.push(self.node.clock.now() - t);
        tally.people += reply["tracks"].as_array().map_or(0, Vec::len);
        if reply.get("plan").is_some() {
            tally.plans += 1;
            tally.risky += usize::from(reply["plan_risk"].as_f64().unwrap_or(0.0) > 0.05);
        }
        if tally.lags.len() < 200 {
            return;
        }
        tally.lags.sort_by(f64::total_cmp);
        let [halved, turned, escaped, all] = lock(&self.node.state).outline_stops;
        let guard = if all > 0 {
            format!("; outline guard: halved {halved}, turn only {turned}, escaped or stood {escaped} of {all} commands")
        } else {
            String::new()
        };
        log_info!(
            &self.node.log,
            "scan to answer: median {:.3} s, 95th {:.3} s; people tracked: {:.1} a frame; plans over the risk threshold: {} of {}{guard}",
            tally.lags[100],
            tally.lags[190],
            tally.people as f64 / 200.0,
            tally.risky,
            tally.plans
        );
        *tally = Tally::default();
    }

    fn publish_footprint(&self, outline: &[[f64; 2]], [x, y, yaw]: Pose, stamp: &Time) {
        let (s, c) = yaw.sin_cos();
        let place = |p: &[f64; 2]| geometry::Point32 {
            x: (x + c * p[0] - s * p[1]) as f32,
            y: (y + s * p[0] + c * p[1]) as f32,
            z: 0.0,
        };
        let msg = geometry::PolygonStamped {
            header: self.node.header(stamp.clone()),
            polygon: geometry::Polygon {
                points: outline.iter().map(place).collect(),
            },
        };
        let _ = lock(&self.node.publish.footprint).publish(&msg);
    }

    fn publish_people(&self, tracks: &Value, stamp: &Time) {
        let person = |p: &Value| {
            let n = |k: usize| p[k].as_f64().unwrap_or(0.0);
            pose_msg(n(0), n(1), n(3).atan2(n(2)))
        };
        let msg = geometry::PoseArray {
            header: self.node.header(stamp.clone()),
            poses: tracks
                .as_array()
                .into_iter()
                .flatten()
                .map(person)
                .collect(),
        };
        let _ = lock(&self.node.publish.people).publish(&msg);
    }
}

pub fn publish_path(node: &Node, plan: &[Point], stamp: &Time) {
    let header = node.header(stamp.clone());
    let place = |p: &Point| geometry::PoseStamped {
        header: header.clone(),
        pose: pose_msg(p[1], p[2], 0.0),
    };
    let msg = Path {
        poses: plan.iter().map(place).collect(),
        header: header.clone(),
    };
    let _ = lock(&node.publish.plan).publish(&msg);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hole_is_told_of_once_when_near() {
        let (hole, mut told) = ([[5.0, 1.0], [5.1, 1.0]], Vec::new());
        assert_eq!(new_drop(&hole, [0.0, 1.0], &mut told), None);
        assert_eq!(new_drop(&hole, [3.0, 1.0], &mut told), Some([5.0, 1.0]));
        assert_eq!(new_drop(&hole, [6.0, 1.0], &mut told), None);
        let other = [[5.0, 1.0], [5.0, 3.0]];
        assert_eq!(new_drop(&other, [4.0, 2.5], &mut told), Some([5.0, 3.0]));
    }
}
