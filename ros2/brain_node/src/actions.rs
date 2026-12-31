//! Nav2's actions: its navigators, planner, controller and behaviours.

use crate::brain::publish_path;
use crate::node::{duration, lock, pose_msg, Node, PathRequest};
use brain_node::follow::{remaining, Point, Velocity};
use brain_node::{wrap, Pose};
use futures::{FutureExt, Stream, StreamExt};
use r2r::builtin_interfaces::msg::Duration;
use r2r::geometry_msgs::msg::PoseStamped;
use r2r::log_error;
use r2r::nav2_msgs::action::{
    BackUp, ComputePathToPose, DriveOnHeading, FollowPath, NavigateThroughPoses, NavigateToPose,
    Spin,
};
use r2r::nav_msgs::msg::Path;
use r2r::{
    ActionServerCancelRequest, ActionServerGoal, ActionServerGoalRequest, WrappedActionTypeSupport,
};
use serde_json::Value;
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::{mpsc, Arc};
use std::time::{Duration as Wall, Instant};

/// How a goal ended.
enum End {
    Succeeded,
    Canceled,
    /// With the error's code and what it says.
    Aborted(u16, String),
}

impl End {
    /// Aborted for no fault: a newer goal took over, or the node was
    /// deactivated.
    fn superseded() -> Self {
        Self::Aborted(0, String::new())
    }

    fn error(code: u16, why: &str) -> Self {
        Self::Aborted(code, why.to_owned())
    }

    fn code(&self) -> u16 {
        match self {
            Self::Aborted(code, _) => *code,
            _ => 0,
        }
    }

    fn why(&self) -> String {
        match self {
            Self::Aborted(_, why) => why.clone(),
            _ => String::new(),
        }
    }
}

/// A goal under way, on its own thread.
pub struct Goal<T: WrappedActionTypeSupport> {
    goal: ActionServerGoal<T>,
    cancel: Arc<AtomicBool>,
    ended: Arc<AtomicBool>,
}

impl<T: WrappedActionTypeSupport + 'static> Goal<T> {
    fn canceled(&self) -> bool {
        self.cancel.load(SeqCst)
    }

    fn end(&mut self, how: &End, result: T::Result) {
        let sent = match how {
            End::Succeeded => self.goal.succeed(result.clone()),
            End::Aborted(..) => self.goal.abort(result.clone()),
            End::Canceled => {
                // Once the server has the cancellation through.
                let t0 = Instant::now();
                while self.goal.is_cancelling().is_ok() && t0.elapsed() < Wall::from_millis(500) {
                    std::thread::sleep(Wall::from_millis(2));
                }
                self.goal.cancel(result.clone())
            }
        };
        if sent.is_err() {
            // Canceled as it ended.
            let _ = self.goal.cancel(result);
        }
        self.ended.store(true, SeqCst);
    }
}

/// Called over and over from the node's loop: takes what has come, and says
/// whether to look for more at once.
pub type Poll = Box<dyn FnMut() -> bool>;

fn watch_cancel(
    mut requests: impl Stream<Item = ActionServerCancelRequest> + Unpin + 'static,
    cancel: Arc<AtomicBool>,
    ended: Arc<AtomicBool>,
) -> Box<dyn FnMut() -> bool> {
    Box::new(move || {
        while let Some(Some(r)) = requests.next().now_or_never() {
            r.accept();
            cancel.store(true, SeqCst);
        }
        !ended.load(SeqCst)
    })
}

/// Take `T`'s goals while the node is active, each run on a thread.
fn serve<T: WrappedActionTypeSupport + 'static>(
    node: &Arc<Node>,
    mut requests: impl Stream<Item = ActionServerGoalRequest<T>> + Unpin + 'static,
    run: fn(&Node, Goal<T>),
) -> Poll
where
    T::Goal: Send,
{
    let node = node.clone();
    let mut cancels: Vec<Box<dyn FnMut() -> bool>> = Vec::new();
    Box::new(move || {
        while let Some(Some(r)) = requests.next().now_or_never() {
            if !node.is_active() {
                let _ = r.reject();
                continue;
            }
            let (goal, cancel_requests) = match r.accept() {
                Ok(g) => g,
                Err(e) => {
                    log_error!(&node.log, "goal not accepted: {e}");
                    continue;
                }
            };
            let (cancel, ended) = (
                Arc::new(AtomicBool::new(false)),
                Arc::new(AtomicBool::new(false)),
            );
            cancels.push(watch_cancel(cancel_requests, cancel.clone(), ended.clone()));
            let goal = Goal {
                goal,
                cancel,
                ended,
            };
            let node = node.clone();
            std::thread::spawn(move || run(&node, goal));
        }
        cancels.retain_mut(|c| c());
        false
    })
}

pub fn servers(ros: &mut r2r::Node, node: &Arc<Node>) -> r2r::Result<Vec<Poll>> {
    Ok(vec![
        serve::<NavigateToPose::Action>(
            node,
            ros.create_action_server("navigate_to_pose")?,
            navigate,
        ),
        serve::<NavigateThroughPoses::Action>(
            node,
            ros.create_action_server("navigate_through_poses")?,
            navigate_through,
        ),
        serve::<ComputePathToPose::Action>(
            node,
            ros.create_action_server("compute_path_to_pose")?,
            compute_path,
        ),
        serve::<FollowPath::Action>(node, ros.create_action_server("follow_path")?, follow_path),
        serve::<Spin::Action>(node, ros.create_action_server("spin")?, spin),
        serve::<BackUp::Action>(node, ros.create_action_server("backup")?, back_up),
        serve::<DriveOnHeading::Action>(
            node,
            ros.create_action_server("drive_on_heading")?,
            drive_on_heading,
        ),
    ])
}

/// A goal's progress is told every so many pauses, 10 times a second.
const TOLD: usize = 5;

fn pause() {
    std::thread::sleep(Wall::from_millis(20));
}

/// Why a plan failed (nav_brain's `plan_error`) as ComputePathToPose's codes.
fn plan_error(why: &str) -> End {
    use ComputePathToPose::Result as R;
    if why.contains("start is blocked") {
        End::error(R::START_OCCUPIED as u16, why)
    } else if why.contains("goal is blocked") {
        End::error(R::GOAL_OCCUPIED as u16, why)
    } else {
        End::error(R::NO_VALID_PATH as u16, why)
    }
}

// --- navigate_to_pose, navigate_through_poses -------------------------------

/// What Nav2's navigators tell as they go.
struct Progress {
    pose: Pose,
    taken_s: f64,
    left_s: f64,
    left_m: f64,
    poses_left: usize,
}

fn navigate(node: &Node, mut g: Goal<NavigateToPose::Action>) {
    let tell = |p: Progress| {
        let _ = g.goal.publish_feedback(NavigateToPose::Feedback {
            current_pose: here(node, p.pose),
            navigation_time: duration(p.taken_s),
            estimated_time_remaining: duration(p.left_s),
            distance_remaining: p.left_m as f32,
            ..Default::default()
        });
    };
    let end = drive(
        node,
        std::slice::from_ref(&g.goal.goal.pose),
        &|| g.canceled(),
        &tell,
    );
    let result = NavigateToPose::Result {
        error_code: end.code(),
        error_msg: end.why(),
    };
    g.end(&end, result);
}

fn navigate_through(node: &Node, mut g: Goal<NavigateThroughPoses::Action>) {
    let tell = |p: Progress| {
        let _ = g.goal.publish_feedback(NavigateThroughPoses::Feedback {
            current_pose: here(node, p.pose),
            navigation_time: duration(p.taken_s),
            estimated_time_remaining: duration(p.left_s),
            distance_remaining: p.left_m as f32,
            number_of_poses_remaining: p.poses_left as i16,
            ..Default::default()
        });
    };
    let end = drive(node, &g.goal.goal.poses, &|| g.canceled(), &tell);
    let result = NavigateThroughPoses::Result {
        error_code: end.code(),
        error_msg: end.why(),
    };
    g.end(&end, result);
}

fn here(node: &Node, [x, y, yaw]: Pose) -> PoseStamped {
    PoseStamped {
        header: node.header(node.clock.stamp()),
        pose: pose_msg(x, y, yaw),
    }
}

/// Go to each pose in turn (passing the ones before the last within
/// `through_tolerance`).
fn drive(
    node: &Node,
    poses: &[PoseStamped],
    canceled: &dyn Fn() -> bool,
    tell: &dyn Fn(Progress),
) -> End {
    use ComputePathToPose::Result as R;
    if poses.is_empty() {
        return End::error(R::UNKNOWN as u16, "no poses");
    }
    let Some(goals) = poses
        .iter()
        .map(|p| node.in_map(p))
        .collect::<Option<Vec<_>>>()
    else {
        return End::error(R::TF_ERROR as u16, "no transform to the map frame");
    };
    let start = node.clock.now();
    for (i, &[gx, gy, gyaw]) in goals.iter().enumerate() {
        let last = i == goals.len() - 1;
        if let Some(end) = drive_to(
            node,
            &goals[i..],
            (gx, gy, last.then_some(gyaw)),
            start,
            canceled,
            tell,
        ) {
            return end;
        }
    }
    End::Succeeded
}

/// Go to the first of `goals`: None once there, or how it ended.
fn drive_to(
    node: &Node,
    goals: &[Pose],
    (gx, gy, gyaw): (f64, f64, Option<f64>),
    start: f64,
    canceled: &dyn Fn() -> bool,
    tell: &dyn Fn(Progress),
) -> Option<End> {
    use ComputePathToPose::Result as R;
    let max_speed = node.p.follow.max_speed.max(1e-6);
    let last = goals.len() == 1;
    let mut moved = 0; // relocalised at the goal, times
    let mut rounds = 0_usize;
    let mut task = node.set_goal(Some([gx, gy]), gyaw);
    loop {
        pause();
        let now = node.clock.now();
        let (stale, plan, error, failing, lost) = {
            let st = lock(&node.state);
            let failing = now - st.plan_ok_at.max(st.goal_set_at);
            (
                st.task != task,
                st.plan.clone(),
                st.last_plan_error.clone(),
                failing,
                st.lost,
            )
        };
        if canceled() {
            if !stale {
                node.set_goal(None, None);
            }
            return Some(End::Canceled);
        }
        if stale || !node.is_active() {
            return Some(End::superseded());
        }
        if let Some(why) = error.filter(|_| failing > node.p.failure_tolerance) {
            node.set_goal(None, None);
            return Some(plan_error(&why));
        }
        let Some(pose) = node.pose(None).filter(|_| !lost) else {
            continue;
        };
        let (mut left_m, mut left_s) = remaining(&plan, [gx, gy], pose, now, max_speed);
        for w in goals.windows(2) {
            let leg = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            left_m += leg;
            left_s += leg / max_speed;
        }
        if rounds.is_multiple_of(TOLD) {
            tell(Progress {
                pose,
                taken_s: now - start,
                left_s,
                left_m,
                poses_left: goals.len(),
            });
        }
        rounds += 1;
        let d = (gx - pose[0]).hypot(gy - pose[1]);
        if !last {
            if d <= node.p.through_tolerance {
                return None;
            }
            continue;
        }
        let turned = |g: f64| wrap(g - pose[2]).abs() <= node.p.follow.yaw_goal_tolerance;
        if d > node.p.follow.goal_tolerance || !(gyaw.is_none_or(turned) || !node.p.use_goal_yaw) {
            continue;
        }
        node.set_goal(None, None);
        match node.moved_at_goal() {
            Ok(false) => return None,
            Ok(true) if moved < 2 => {
                moved += 1;
                task = node.set_goal(Some([gx, gy]), gyaw);
            }
            Ok(true) => return Some(End::error(R::UNKNOWN as u16, "relocalised")),
            Err(why) => return Some(End::error(R::UNKNOWN as u16, &why)),
        }
    }
}

// --- compute_path_to_pose, follow_path --------------------------------------

/// A plan as a Path, each pose facing the way the path goes (the last as the
/// one before).
fn path_msg(node: &Node, points: &[Point]) -> Path {
    let header = node.header(node.clock.stamp());
    let place = |(k, p): (usize, &Point)| {
        let j = (k + 1).min(points.len() - 1);
        let yaw = if j > 0 {
            let (a, b) = (points[j - 1], points[j]);
            (b[2] - a[2]).atan2(b[1] - a[1])
        } else {
            0.0
        };
        PoseStamped {
            header: header.clone(),
            pose: pose_msg(p[1], p[2], yaw),
        }
    };
    Path {
        poses: points.iter().enumerate().map(place).collect(),
        header: header.clone(),
    }
}

/// The brain's path from the robot (or `start`, with `use_start`) to `goal`,
/// around where people will be, without changing what the robot is doing.
fn compute_path(node: &Node, mut g: Goal<ComputePathToPose::Action>) {
    let mut result = ComputePathToPose::Result::default();
    let end = match ask_path(node, &g.goal.goal) {
        Err(end) => end,
        Ok(reply) => {
            result.planning_time = duration(reply["path_ms"].as_f64().unwrap_or(0.0) * 1e-3);
            if let Some(why) = reply["path_error"].as_str().filter(|w| !w.is_empty()) {
                plan_error(why)
            } else {
                let points: Vec<Point> =
                    serde_json::from_value(reply["path"].clone()).unwrap_or_default();
                result.path = path_msg(node, &points);
                End::Succeeded
            }
        }
    };
    (result.error_code, result.error_msg) = (end.code(), end.why());
    g.end(&end, result);
}

fn ask_path(node: &Node, asked: &ComputePathToPose::Goal) -> Result<Value, End> {
    use ComputePathToPose::Result as R;
    let lost = || End::error(R::TF_ERROR as u16, "no transform to the map frame");
    let [x, y, _] = node.in_map(&asked.goal).ok_or_else(lost)?;
    let from = if asked.use_start {
        let [x, y, _] = node.in_map(&asked.start).ok_or_else(lost)?;
        Some([x, y])
    } else {
        None
    };
    let (done, answer) = mpsc::channel();
    let to = [x, y];
    lock(&node.state)
        .path_requests
        .push_back(PathRequest { to, from, done });
    let t0 = Instant::now();
    loop {
        match answer.recv_timeout(Wall::from_millis(50)) {
            Ok(reply) => return Ok(reply),
            Err(mpsc::RecvTimeoutError::Timeout)
                if node.is_active() && t0.elapsed() < Wall::from_secs(10) => {}
            Err(_) => {
                lock(&node.state)
                    .path_requests
                    .retain(|r| r.to != to || r.from != from);
                return Err(End::error(
                    R::TIMEOUT as u16,
                    "the brain did not answer (no scan?)",
                ));
            }
        }
    }
}

/// Follow the given path at up to `max_speed` (speed zones and the collision
/// monitor still apply), ending at its last pose and heading; no planning
/// around people meanwhile.
fn follow_path(node: &Node, mut g: Goal<FollowPath::Action>) {
    let end = follow(node, &g);
    let result = FollowPath::Result {
        error_code: end.code(),
        error_msg: end.why(),
        ..Default::default()
    };
    g.end(&end, result);
}

fn follow(node: &Node, g: &Goal<FollowPath::Action>) -> End {
    use FollowPath::Result as R;
    let poses = &g.goal.goal.path.poses;
    let Some(poses) = poses
        .iter()
        .map(|p| node.in_map(p))
        .collect::<Option<Vec<_>>>()
    else {
        return End::error(R::TF_ERROR as u16, "no transform to the map frame");
    };
    let Some(&[gx, gy, gyaw]) = poses.last() else {
        return End::error(R::INVALID_PATH as u16, "empty path");
    };
    let Some(pose) = node.pose(None) else {
        return End::error(R::TF_ERROR as u16, "no robot pose");
    };
    // Timed at full speed from where the robot is, along the path.
    let (mut t, mut last) = (node.clock.now(), pose);
    let mut timed = Vec::with_capacity(poses.len());
    for p in poses {
        t += (p[0] - last[0]).hypot(p[1] - last[1]) / node.p.follow.max_speed.max(1e-6);
        timed.push([t, p[0], p[1]]);
        last = p;
    }
    let task = node.set_goal(Some([gx, gy]), Some(gyaw));
    publish_path(node, &timed, &node.clock.stamp());
    {
        let mut st = lock(&node.state);
        st.following = true;
        st.plan = Arc::new(timed);
    }
    let (mut progress_at, mut progress) = (node.clock.now(), pose);
    let mut rounds = 0_usize;
    loop {
        pause();
        let (stale, twist) = {
            let st = lock(&node.state);
            (st.task != task, st.twist)
        };
        if g.canceled() {
            if !stale {
                node.set_goal(None, None);
            }
            return End::Canceled;
        }
        if stale || !node.is_active() {
            return End::superseded();
        }
        let Some(pose) = node.pose(None) else {
            continue;
        };
        let d = (gx - pose[0]).hypot(gy - pose[1]);
        if rounds.is_multiple_of(TOLD) {
            let _ = g.goal.publish_feedback(FollowPath::Feedback {
                distance_to_goal: d as f32,
                speed: twist.0.hypot(twist.1) as f32,
            });
        }
        rounds += 1;
        let there = d <= node.p.follow.goal_tolerance;
        if there
            && (!node.p.use_goal_yaw
                || wrap(gyaw - pose[2]).abs() <= node.p.follow.yaw_goal_tolerance)
        {
            node.set_goal(None, None);
            return End::Succeeded;
        }
        // Progress: 0.1 m (or a turn at the end) every 10 s.
        if there || (pose[0] - progress[0]).hypot(pose[1] - progress[1]) > 0.1 {
            (progress_at, progress) = (node.clock.now(), pose);
        } else if node.clock.now() - progress_at > 10.0 {
            node.set_goal(None, None);
            return End::error(R::FAILED_TO_MAKE_PROGRESS as u16, "no progress for 10 s");
        }
    }
}

// --- spin, backup, drive_on_heading -----------------------------------------

/// A behaviour: a velocity until `done` has gone far enough.
struct Behaviour<'a> {
    velocity: Velocity,
    allowance_s: f64,
    /// How far it has gone at a pose (from the start's), and whether that
    /// is enough.
    done: &'a mut dyn FnMut(Pose, Pose) -> (f64, bool),
    tell: &'a dyn Fn(f64),
    canceled: &'a dyn Fn() -> bool,
}

/// Run it: how it ended (`Err` true: out of time; false: no pose), and how
/// long it took.
fn behave(node: &Node, b: Behaviour) -> (Result<End, bool>, f64) {
    let Some(start) = node.pose(None) else {
        return (Err(false), 0.0);
    };
    let task = node.set_goal(None, None);
    lock(&node.state).behaviour = Some(b.velocity);
    let t0 = node.clock.now();
    let (end, elapsed) = loop {
        pause();
        let stale = lock(&node.state).task != task;
        let elapsed = node.clock.now() - t0;
        if (b.canceled)() {
            break (Ok(End::Canceled), elapsed);
        }
        if stale || !node.is_active() {
            break (Ok(End::superseded()), elapsed);
        }
        let Some(pose) = node.pose(None) else {
            continue;
        };
        let (gone, enough) = (b.done)(start, pose);
        (b.tell)(gone);
        if enough {
            break (Ok(End::Succeeded), elapsed);
        }
        if b.allowance_s > 0.0 && elapsed > b.allowance_s {
            break (Err(true), elapsed);
        }
    };
    {
        let mut st = lock(&node.state);
        if st.task == task {
            st.behaviour = None;
        }
    }
    node.command([0.0; 3]);
    (end, elapsed)
}

fn seconds_of(d: &Duration) -> f64 {
    f64::from(d.sec) + f64::from(d.nanosec) * 1e-9
}

/// A behaviour's end as `$action`'s, with its own error codes, sent.
macro_rules! finish {
    ($action:ident, $g:ident, $ended:expr) => {{
        use $action::Result as R;
        let (end, elapsed) = $ended;
        let end = end.unwrap_or_else(|late| {
            if late {
                End::error(R::TIMEOUT as u16, "time allowance exceeded")
            } else {
                End::error(R::TF_ERROR as u16, "no robot pose")
            }
        });
        let result = $action::Result {
            total_elapsed_time: duration(elapsed),
            error_code: end.code(),
            error_msg: end.why(),
        };
        $g.end(&end, result);
    }};
}

/// Turn in place by `target_yaw` (rad, signed).
fn spin(node: &Node, mut g: Goal<Spin::Action>) {
    let target = f64::from(g.goal.goal.target_yaw);
    let turn = node.p.follow.max_turn.min(1.0);
    let (mut last, mut turned) = (None, 0.0);
    let ended = behave(
        node,
        Behaviour {
            velocity: [0.0, 0.0, if target >= 0.0 { turn } else { -turn }],
            allowance_s: seconds_of(&g.goal.goal.time_allowance),
            done: &mut |start, pose| {
                turned += wrap(pose[2] - last.unwrap_or(start[2]));
                last = Some(pose[2]);
                (f64::abs(turned), f64::abs(turned) >= target.abs() - 0.02)
            },
            tell: &|gone| {
                let _ = g.goal.publish_feedback(Spin::Feedback {
                    angular_distance_traveled: gone as f32,
                });
            },
            canceled: &|| g.canceled(),
        },
    );
    finish!(Spin, g, ended);
}

/// Drive straight by `$target.x` m at `speed`: back, or ahead (or, asked
/// with both negative, back).
macro_rules! straight {
    ($name:ident, $action:ident, $direction:expr) => {
        fn $name(node: &Node, mut g: Goal<$action::Action>) {
            let asked = &g.goal.goal;
            let (x, given) = (asked.target.x, f64::from(asked.speed));
            let (far, speed) = (x.abs(), given.abs().min(node.p.follow.max_speed));
            let direction: Option<f64> = $direction(x, given);
            let Some(direction) = direction.filter(|_| far > 0.0 && speed > 0.0) else {
                let why = "distance and speed must be non-zero (and of one sign)";
                let end = End::error($action::Result::INVALID_INPUT as u16, why);
                let result = $action::Result {
                    error_code: end.code(),
                    error_msg: end.why(),
                    ..Default::default()
                };
                return g.end(&end, result);
            };
            let ended = behave(
                node,
                Behaviour {
                    velocity: [direction * speed, 0.0, 0.0],
                    allowance_s: seconds_of(&asked.time_allowance),
                    done: &mut |start, pose| {
                        let gone = (pose[0] - start[0]).hypot(pose[1] - start[1]);
                        (gone, gone >= far)
                    },
                    tell: &|gone| {
                        let _ = g.goal.publish_feedback($action::Feedback {
                            distance_traveled: gone as f32,
                        });
                    },
                    canceled: &|| g.canceled(),
                },
            );
            finish!($action, g, ended);
        }
    };
}

straight!(back_up, BackUp, |_, _| Some(-1.0));
straight!(drive_on_heading, DriveOnHeading, |x: f64, speed: f64| {
    ((x < 0.0) == (speed < 0.0)).then_some(if x < 0.0 { -1.0 } else { 1.0 })
});
