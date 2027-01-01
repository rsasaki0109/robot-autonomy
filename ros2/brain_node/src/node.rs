//! What the node knows and does between messages: the state every thread
//! shares, what each message changes in it, and the control loop.

use crate::params::Params;
use brain_node::follow::{Follow, Guard, Guarded, Point, Task, Velocity};
use brain_node::foresee::{foresee, People, Robot, Walls as WallCells};
use brain_node::localise::{sigma, Tracker};
use brain_node::locate::{about, Answer, Locator, View};
use brain_node::map_file;
use brain_node::odometry::{Attitude, Odometry};
use brain_node::pace::Pace;
use brain_node::relocalise::{scan_points, Relocaliser};
use brain_node::tf::{yaw_of, Buffer, Transform};
use brain_node::{carried, compose, inverse, wrap, Pose};
use r2r::builtin_interfaces::msg::{Duration as DurationMsg, Time};
use r2r::geometry_msgs::msg as geometry;
use r2r::nav_msgs::msg::{MapMetaData, OccupancyGrid, Path};
use r2r::sensor_msgs::msg::{Imu, LaserScan, PointCloud2};
use r2r::std_msgs::msg::Header;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::{log_info, log_warn, Publisher};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering::SeqCst};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime};

/// CostmapFilterInfo's types.
const KEEPOUT: u8 = 0;
const SPEED_PERCENT: u8 = 1;
const SPEED_ABSOLUTE: u8 = 2;

/// How long a scan waits for the transform of its time, at most.
pub const TF_WAIT: Duration = Duration::from_millis(100);

/// With `locate`: the scan not fitting for this long (s), the robot is looked
/// for over the whole map.
const LOST_FOR_GOOD_S: f64 = 10.0;

/// How often the node gives its odometry's transform, with `imu_topic` (s).
const ODOMETRY_S: f64 = 1.0 / 30.0;

pub fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

pub fn nanos(t: &Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

pub fn seconds(t: &Time) -> f64 {
    nanos(t) as f64 * 1e-9
}

fn stamp(ns: i64) -> Time {
    Time {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}

pub fn duration(s: f64) -> DurationMsg {
    let Time { sec, nanosec } = stamp(((s * 1e9) as i64).max(0));
    DurationMsg { sec, nanosec }
}

/// ROS time: `/clock`'s with `use_sim_time`, else the system's.
pub struct Clock {
    sim: Option<AtomicI64>,
}

impl Clock {
    fn nanos(&self) -> i64 {
        match &self.sim {
            Some(t) => t.load(SeqCst),
            None => SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .map_or(0, |d| d.as_nanos() as i64),
        }
    }

    pub fn now(&self) -> f64 {
        self.nanos() as f64 * 1e-9
    }

    pub fn stamp(&self) -> Time {
        stamp(self.nanos())
    }
}

/// The map: its cells as runs of equal ones, wall (100), free (0) or unknown
/// (-1), and the cells themselves where something needs them.
pub struct Map {
    pub info: MapMetaData,
    pub runs: Vec<(i8, usize)>,
    cells: Vec<i8>,
}

impl Map {
    fn wall_cells(&self) -> WallCells {
        let (mut cells, mut k) = (Vec::new(), 0);
        for &(what, n) in &self.runs {
            if what >= 50 {
                cells.extend(k as u32..(k + n) as u32);
            }
            k += n;
        }
        let at = &self.info.origin.position;
        WallCells {
            cells,
            width: self.info.width as usize,
            resolution: f64::from(self.info.resolution),
            origin: [at.x, at.y],
        }
    }
}

impl Map {
    /// Whether each cell is known to be free.
    fn free(&self) -> Vec<bool> {
        let runs = self.runs.iter();
        runs.flat_map(|&(what, n)| std::iter::repeat_n(what == 0, n))
            .collect()
    }

    /// To fit scans to it.
    fn fitting(&self) -> Relocaliser {
        let w = self.wall_cells();
        let size = (w.width, self.info.height as usize);
        let cells = w.cells.iter().map(|k| *k as usize);
        Relocaliser::new(cells, size, w.resolution, w.origin)
    }
}

fn runs(cells: &[i8]) -> Vec<(i8, usize)> {
    let mut out: Vec<(i8, usize)> = Vec::new();
    for &v in cells {
        let v = if v >= 50 { 100 } else { v.clamp(-1, 0) };
        match out.last_mut() {
            Some((last, n)) if *last == v => *n += 1,
            _ => out.push((v, 1)),
        }
    }
    out
}

/// The centre of cell `k` of a grid.
fn centre(info: &MapMetaData, k: usize) -> [f64; 2] {
    let (w, res) = (info.width as usize, f64::from(info.resolution));
    [
        info.origin.position.x + ((k % w) as f64 + 0.5) * res,
        info.origin.position.y + ((k / w) as f64 + 0.5) * res,
    ]
}

/// The grid's value at (x, y), None off it.
fn value_at(grid: &OccupancyGrid, x: f64, y: f64) -> Option<i8> {
    let res = f64::from(grid.info.resolution);
    let i = ((x - grid.info.origin.position.x) / res).floor();
    let j = ((y - grid.info.origin.position.y) / res).floor();
    let on =
        i >= 0.0 && j >= 0.0 && i < f64::from(grid.info.width) && j < f64::from(grid.info.height);
    on.then(|| grid.data[j as usize * grid.info.width as usize + i as usize])
}

/// What the robot saw: a laser's scan or a lidar's cloud.
#[derive(Clone)]
pub enum Seen {
    Scan(Arc<LaserScan>),
    Cloud(Arc<PointCloud2>),
}

impl Seen {
    pub fn header(&self) -> &Header {
        match self {
            Self::Scan(s) => &s.header,
            Self::Cloud(c) => &c.header,
        }
    }
}

/// A Nav2 costmap filter: a mask and what its values mean.
struct Filter {
    topic: String,
    kind: u8,
    base: f32,
    multiplier: f32,
    mask: Option<Arc<OccupancyGrid>>,
}

/// A path asked of the brain, for ComputePathToPose.
pub struct PathRequest {
    pub to: [f64; 2],
    pub from: Option<[f64; 2]>,
    /// Where its answer goes.
    pub done: Sender<serde_json::Value>,
}

#[derive(Default)]
pub struct State {
    pub seen: Option<Seen>,
    pub map: Option<Arc<Map>>,
    pub map_sent: bool,
    /// The robot's velocity ahead and to the left, from `/odom`, and when.
    pub twist: (f64, f64),
    /// How fast it turns, from `/odom` (rad/s).
    turning: f64,
    /// The people the brain last saw, for `foresee`.
    pub people: Arc<People>,
    pub odom_at: Option<f64>,
    /// With `localise`: the odometry's frame on the map.
    odom_on_map: Option<Pose>,
    /// With `localise` and `points`: it is not where it thinks it is.
    pub lost: bool,
    /// With `localise`: how much faster forward than the wheels (m/s).
    faster: f64,
    /// `/odom` as (t, x, y), for `slip_check`.
    odom: VecDeque<[f64; 3]>,
    pub goal: Option<[f64; 2]>,
    pub goal_yaw: Option<f64>,
    pub plan: Arc<Vec<Point>>,
    /// With a footprint: the plan's heading at each point.
    pub facing: Arc<Vec<f64>>,
    /// Bumped by every new goal; a running one sees it and ends.
    pub task: u64,
    pub goal_set_at: f64,
    /// When the brain last planned to the goal.
    pub plan_ok_at: f64,
    /// Why the last plan failed, if it did.
    pub last_plan_error: Option<String>,
    /// Following a given path (FollowPath), not planning.
    pub following: bool,
    /// What a behaviour (Spin, BackUp...) commands.
    pub behaviour: Option<Velocity>,
    pub path_requests: VecDeque<PathRequest>,
    pub footprint: Option<Vec<[f64; 2]>>,
    /// AMCL's standard deviation of position (m).
    pub loc_sigma: f64,
    filters: Vec<Filter>,
    slip_until: f64,
    /// With `learn_speed`: the fastest it goes (m/s) and turns (rad/s), where
    /// that is less than told.
    top: [Option<f64>; 2],
    /// Commands the outline guard halved, turned only, escaped, of all.
    pub outline_stops: [usize; 4],
}

pub enum CmdVel {
    Plain(Publisher<geometry::Twist>),
    Stamped(Publisher<geometry::TwistStamped>),
}

pub struct Publishers {
    pub cmd: Mutex<CmdVel>,
    /// How the body is to be turned on its legs, for a brain with `--nod`.
    pub body: Option<Mutex<Publisher<geometry::Pose>>>,
    pub plan: Mutex<Publisher<Path>>,
    pub people: Mutex<Publisher<geometry::PoseArray>>,
    pub footprint: Mutex<Publisher<geometry::PolygonStamped>>,
    pub tf: Option<Mutex<Publisher<TFMessage>>>,
    /// The map, when it is read from `map`.
    pub map: Option<Mutex<Publisher<OccupancyGrid>>>,
    pub initial: Option<Mutex<Publisher<geometry::PoseWithCovarianceStamped>>>,
    /// Where the robot is, as AMCL tells it, with `localise`.
    pub place: Option<Mutex<Publisher<geometry::PoseWithCovarianceStamped>>>,
}

/// With `localise`: the map to fit scans to, and where the robot is on it.
#[derive(Default)]
struct Localising {
    /// Made from the map it is with.
    walls: Option<(Arc<Map>, Arc<Relocaliser>)>,
    tracker: Option<Tracker>,
    /// While there is no tracker, with `locate`.
    looking: Looking,
    lost: bool,
    /// The scan to fit next, once TF can say where the wheels had the robot.
    next: Option<Arc<LaserScan>>,
    /// The last scan fitted (ns).
    fitted_at: i64,
    /// When it was last put somewhere by hand (ns).
    put_at: i64,
}

/// Finding the robot on the map, told nothing.
#[derive(Default)]
struct Looking {
    locator: Locator,
    /// The search for one view, on a thread of its own, with the odometry's
    /// place of that view.
    search: Option<JoinHandle<(Locator, Answer)>>,
    odom: Pose,
    /// What the log was last told.
    said: Option<bool>,
}

/// The scan's fit to the map.
#[derive(Default)]
struct Fitting {
    /// Made from the map it is with.
    relocaliser: Option<(Arc<Map>, Relocaliser)>,
    relocalised_at: f64,
}

/// Wakes whoever waits for what has come since they last looked.
#[derive(Default)]
pub struct Bell {
    rung: Mutex<bool>,
    ring: Condvar,
}

impl Bell {
    pub fn ring(&self) {
        *lock(&self.rung) = true;
        self.ring.notify_one();
    }

    /// Until it rings, or has rung since the last wait; `at_most` this long.
    pub fn wait(&self, at_most: Duration) {
        let rung = lock(&self.rung);
        let waited = self.ring.wait_timeout_while(rung, at_most, |r| !*r);
        *waited.unwrap_or_else(PoisonError::into_inner).0 = false;
    }
}

pub struct Node {
    /// Rung at every scan or cloud.
    pub scanned: Bell,
    pub p: Params,
    pub log: String,
    pub clock: Clock,
    pub publish: Publishers,
    pub active: AtomicBool,
    pub state: Mutex<State>,
    tf: Mutex<Buffer>,
    /// With `imu_topic`.
    odometry: Mutex<Odometry>,
    /// With `scan_match`: the correction on AMCL's pose, and when.
    correction: Mutex<Option<(Pose, f64)>>,
    /// With `localise`.
    localising: Mutex<Localising>,
    /// How the robot lies, with `localise` and `imu_topic`.
    attitude: Mutex<Attitude>,
    /// One search at a time.
    fitting: Mutex<Fitting>,
    /// With `locate`: the way it turns, looking for room.
    looking_round: Mutex<f64>,
    /// With `learn_speed`: ahead and turning.
    paces: Mutex<[Pace; 2]>,
    /// Going backward (with `reverse`).
    backing: Mutex<bool>,
    /// The map's wall cells' centres, and the map.
    walls: Mutex<Option<Walls>>,
    /// The map's wall cells, for `foresee`.
    wall_cells: Mutex<Option<(Arc<Map>, WallCells)>>,
    /// Scans as (t, ranges), for `slip_check`.
    scans: Mutex<VecDeque<(f64, Arc<LaserScan>)>>,
}

pub fn quaternion(yaw: f64) -> geometry::Quaternion {
    let (z, w) = (yaw / 2.0).sin_cos();
    geometry::Quaternion {
        x: 0.0,
        y: 0.0,
        z,
        w,
    }
}

pub fn pose_msg(x: f64, y: f64, yaw: f64) -> geometry::Pose {
    geometry::Pose {
        position: geometry::Point { x, y, z: 0.0 },
        orientation: quaternion(yaw),
    }
}

fn transform_msg(
    (parent, child): (&String, &String),
    at: &Time,
    [x, y, yaw]: Pose,
) -> geometry::TransformStamped {
    geometry::TransformStamped {
        header: Header {
            stamp: at.clone(),
            frame_id: parent.clone(),
        },
        child_frame_id: child.clone(),
        transform: geometry::Transform {
            translation: geometry::Vector3 { x, y, z: 0.0 },
            rotation: quaternion(yaw),
        },
    }
}

fn facing_of(q: &geometry::Quaternion) -> f64 {
    yaw_of([q.x, q.y, q.z, q.w])
}

/// The centres of a map's wall cells.
type Walls = (Arc<Map>, Vec<[f64; 2]>);

/// A scan's returns in the robot's frame, the pose at its time, and the scan.
type OnMap = (Vec<[f64; 2]>, Pose, Arc<LaserScan>);

impl Node {
    pub fn new(p: Params, log: String, publish: Publishers) -> Self {
        let state = State {
            footprint: p.footprint.clone(),
            slip_until: f64::NEG_INFINITY,
            ..State::default()
        };
        let clock = Clock {
            sim: p.use_sim_time.then(AtomicI64::default),
        };
        Self {
            scanned: Bell::default(),
            p,
            log,
            clock,
            publish,
            active: AtomicBool::new(false),
            state: Mutex::new(state),
            tf: Mutex::default(),
            odometry: Mutex::default(),
            correction: Mutex::default(),
            localising: Mutex::default(),
            attitude: Mutex::default(),
            fitting: Mutex::new(Fitting {
                relocalised_at: f64::NEG_INFINITY,
                ..Fitting::default()
            }),
            paces: Mutex::default(),
            backing: Mutex::default(),
            walls: Mutex::default(),
            wall_cells: Mutex::default(),
            scans: Mutex::default(),
            looking_round: Mutex::default(),
        }
    }

    pub fn is_active(&self) -> bool {
        self.active.load(SeqCst)
    }

    pub fn header(&self, stamp: Time) -> Header {
        Header {
            stamp,
            frame_id: self.p.map_frame.clone(),
        }
    }

    // --- inputs -----------------------------------------------------------

    pub fn on_clock(&self, t: &Time) {
        if let Some(sim) = &self.clock.sim {
            let was = sim.swap(nanos(t), SeqCst);
            if nanos(t) < was - 1_000_000_000 {
                lock(&self.tf).clear(); // the simulation started over
                let mut l = lock(&self.localising);
                (l.tracker, l.looking) = (None, Looking::default());
            }
        }
    }

    pub fn on_tf(&self, transforms: &[geometry::TransformStamped], fixed: bool) {
        let mut tf = lock(&self.tf);
        for t in transforms {
            let own = self.p.imu_topic.is_some() || self.p.odom_tf;
            if own && t.child_frame_id == self.p.base_frame {
                continue; // the node's own, back again
            }
            if self.p.localise && t.child_frame_id == self.p.odom_frame {
                continue; // likewise
            }
            let (o, q) = (&t.transform.translation, &t.transform.rotation);
            let place = Transform {
                t: [o.x, o.y, o.z],
                q: [q.x, q.y, q.z, q.w],
            };
            tf.insert(
                &t.header.frame_id,
                &t.child_frame_id,
                nanos(&t.header.stamp),
                place,
                fixed,
            );
        }
    }

    /// The map of `map`'s file, as `/map` would have it.
    pub fn map_from_file(&self) -> Result<Option<OccupancyGrid>, String> {
        let Some(path) = &self.p.map else {
            return Ok(None);
        };
        let m = map_file::load(path)?;
        let [x, y, yaw] = m.origin;
        let info = MapMetaData {
            map_load_time: self.clock.stamp(),
            resolution: m.resolution as f32,
            width: m.width as u32,
            height: m.height as u32,
            origin: pose_msg(x, y, yaw),
        };
        let header = self.header(self.clock.stamp());
        let data = m.cells;
        Ok(Some(OccupancyGrid { header, info, data }))
    }

    /// The same told on `/map`, once somebody listens (RViz, say): until
    /// then it takes no memory. Whether it has been.
    pub fn told_map(&self) -> bool {
        let Some(to) = &self.publish.map else {
            return true;
        };
        let to = lock(to);
        if to.get_inter_process_subscription_count().unwrap_or(0) == 0 {
            return false;
        }
        match self.map_from_file() {
            Ok(Some(m)) => {
                let _ = to.publish(&m);
            }
            Ok(None) => {}
            Err(e) => log_warn!(&self.log, "not told on /map: {e}"),
        }
        true
    }

    pub fn on_map(&self, m: OccupancyGrid) {
        let map = Map {
            runs: runs(&m.data),
            info: m.info,
            cells: if self.p.keeps_map() {
                m.data
            } else {
                Vec::new()
            },
        };
        let mut st = lock(&self.state);
        st.map = Some(Arc::new(map));
        st.map_sent = false;
    }

    /// A costmap filter; whether its mask's topic is a new one.
    pub fn on_filter_info(&self, info: &r2r::nav2_msgs::msg::CostmapFilterInfo) -> bool {
        let mut st = lock(&self.state);
        if info.type_ == KEEPOUT {
            st.map_sent = false;
        }
        let topic = &info.filter_mask_topic;
        let known = st.filters.iter_mut().find(|f| f.topic == *topic);
        let new = known.is_none();
        if let Some(f) = known {
            (f.kind, f.base, f.multiplier) = (info.type_, info.base, info.multiplier);
        } else {
            log_info!(&self.log, "costmap filter (type {}) on {topic}", info.type_);
            st.filters.push(Filter {
                topic: topic.clone(),
                kind: info.type_,
                base: info.base,
                multiplier: info.multiplier,
                mask: None,
            });
        }
        new
    }

    pub fn on_mask(&self, topic: &str, m: OccupancyGrid) {
        log_info!(
            &self.log,
            "filter mask {topic}: {} x {}",
            m.info.width,
            m.info.height
        );
        let mut st = lock(&self.state);
        let Some(f) = st.filters.iter_mut().find(|f| f.topic == topic) else {
            return;
        };
        f.mask = Some(Arc::new(m));
        if f.kind == KEEPOUT {
            st.map_sent = false;
        }
    }

    pub fn on_scan(&self, scan: LaserScan) {
        let scan = Arc::new(scan);
        lock(&self.state).seen = Some(Seen::Scan(scan.clone()));
        self.scanned.ring();
        if self.p.localise {
            lock(&self.localising).next = Some(scan.clone());
        }
        if self.p.slip_check {
            self.check_slip(scan);
        }
    }

    // --- where the robot is on the map (`localise`) -------------------------

    /// `/initialpose`: the robot is put there.
    pub fn on_initial_pose(&self, m: &geometry::PoseWithCovarianceStamped) {
        let p = &m.pose.pose;
        let pose = [p.position.x, p.position.y, facing_of(&p.orientation)];
        let odom = lock(&self.tf).lookup(&self.p.odom_frame, &self.p.base_frame, None);
        let Some((odom, at)) = odom else {
            return log_warn!(&self.log, "initial pose: no odometry yet, not taken");
        };
        let tracker = Tracker::new(pose, odom.flat());
        self.put_on_map(tracker.odom_at(), at);
        let mut l = lock(&self.localising);
        (l.tracker, l.lost) = (Some(tracker), false);
        l.looking = Looking::default();
        l.put_at = at;
        drop(l);
        self.tell_place(pose, 0.0, &stamp(at));
    }

    /// With `points`, the brain fits them to the walls (its `--place`): the
    /// robot was at `here` when the cloud was taken, at `when`; or `lost`, as
    /// what it saw is not there on its map.
    pub fn found_at(&self, here: Pose, when: &Time, lost: bool) {
        let at = nanos(when);
        let odom = lock(&self.tf).lookup(&self.p.odom_frame, &self.p.base_frame, Some(at));
        let Some((odom, _)) = odom.filter(|_| at > lock(&self.localising).put_at) else {
            return;
        };
        let was = {
            let mut st = lock(&self.state);
            if st.lost != lost && !st.following {
                // It was from where the robot is not.
                (st.plan, st.facing) = Default::default();
            }
            std::mem::replace(&mut st.lost, lost)
        };
        if lost && !was {
            log_warn!(
                &self.log,
                "lost: what it sees is not on the map here: looks for itself (while it \
                 makes the map: leaves it as it is; drive it back to where it has been)"
            );
        } else if was && !lost {
            log_info!(
                &self.log,
                "back on the map at {:.2}, {:.2}",
                here[0],
                here[1]
            );
        }
        let odom_at = compose(here, inverse(odom.flat()));
        self.put_on_map(odom_at, at);
        if self.p.imu_topic.is_none() {
            self.tell_odom_at(odom_at, at);
        }
        self.tell_place(here, if lost { LOST_FOR_GOOD_S } else { 0.0 }, when);
    }

    /// Fits the latest scan to the map, if there is a new one.
    pub fn localise(&self) {
        let mut l = lock(&self.localising);
        if let Some(scan) = l.next.take() {
            if !self.fit_scan(&mut l, &scan) {
                l.next = Some(scan);
            }
        }
    }

    /// False when the scan cannot be placed yet.
    fn fit_scan(&self, l: &mut Localising, scan: &LaserScan) -> bool {
        let Some(map) = lock(&self.state).map.clone() else {
            return false;
        };
        let at = nanos(&scan.header.stamp);
        let (odom, laser) = {
            let tf = lock(&self.tf);
            let odom = tf.lookup(&self.p.odom_frame, &self.p.base_frame, Some(at));
            let laser = tf.lookup(&self.p.base_frame, &scan.header.frame_id, None);
            let (Some(odom), Some(laser)) = (odom, laser) else {
                return false;
            };
            (odom.0.flat(), laser.0.flat())
        };
        if l.tracker.is_none() && !self.p.locate {
            return true;
        }
        if !l.walls.as_ref().is_some_and(|w| Arc::ptr_eq(&w.0, &map)) {
            l.walls = Some((map.clone(), Arc::new(map.fitting())));
            if l.tracker.is_none() {
                l.looking = Looking::default(); // another map
            }
        }
        let Some((_, walls)) = l.walls.clone() else {
            return false;
        };
        let (a0, da) = (f64::from(scan.angle_min), f64::from(scan.angle_increment));
        let view = || {
            let how = (a0, da, f64::from(scan.range_max));
            View::new(&scan.ranges, how, laser, odom)
        };
        let Some(tracker) = &mut l.tracker else {
            if !self.tipped() {
                l.tracker = self.look(&mut l.looking, &map, walls, view());
            }
            return true;
        };
        let reach = f64::from(scan.range_max).min(self.p.localise_range);
        let points = scan_points(&scan.ranges, a0, da, laser, reach);
        l.fitted_at = at;
        let here = tracker.scan(&walls, &points, odom, at as f64 * 1e-9, !self.tipped());
        let (odom_at, lost_s) = (tracker.odom_at(), tracker.lost_s());
        lock(&self.state).faster = tracker.faster();
        if (lost_s > 2.0) != l.lost {
            l.lost = lost_s > 2.0;
            if l.lost {
                let why = if self.tipped() { ": tipped over" } else { "" };
                log_warn!(
                    &self.log,
                    "the scan does not fit the map{why}: looking around"
                );
            } else {
                log_info!(
                    &self.log,
                    "back on the map at {:.2}, {:.2}",
                    here[0],
                    here[1]
                );
            }
        }
        // Lost for good, near where it was: it may be anywhere (picked up and
        // set down, or never where it was told).
        if self.p.locate && lost_s > LOST_FOR_GOOD_S && !self.tipped() {
            if let Some(found) = self.look(&mut l.looking, &map, walls, view()) {
                l.tracker = Some(found);
                return true; // the next scan tells where
            }
        } else if lost_s == 0.0 {
            l.looking = Looking::default();
        }
        self.put_on_map(odom_at, at);
        if self.p.imu_topic.is_none() {
            self.tell_odom_at(odom_at, at);
        }
        self.tell_place(here, lost_s, &scan.header.stamp);
        true
    }

    /// With `locate`, told no place yet: looks for the scan over the whole
    /// map. The tracker once it is found.
    fn look(
        &self,
        l: &mut Looking,
        map: &Arc<Map>,
        walls: Arc<Relocaliser>,
        view: View,
    ) -> Option<Tracker> {
        if let Some(search) = l.search.take_if(|s| s.is_finished()) {
            let (locator, answer) = search.join().unwrap_or_default();
            l.locator = locator;
            if let Answer::Here(at) = answer {
                let [x, y, yaw] = at;
                let turn = yaw.to_degrees();
                log_info!(&self.log, "found itself at {x:.2}, {y:.2}, {turn:.0} deg");
                return Some(Tracker::new(at, l.odom));
            }
            let alike = answer != Answer::Unsure(0);
            if l.said != Some(alike) {
                l.said = Some(alike);
                let why = if alike {
                    "more than one place on the map looks like this"
                } else {
                    "no place on the map looks like this"
                };
                log_warn!(
                    &self.log,
                    "where is this? {why}: looks on as it moves (a goal, /cmd_vel, by hand)"
                );
            }
        }
        if l.search.is_none() && l.locator.wants(view.odom) {
            l.odom = view.odom;
            let (mut locator, map) = (std::mem::take(&mut l.locator), map.clone());
            l.search = Some(std::thread::spawn(move || {
                let answer = locator.look(&walls, &map.free(), view);
                (locator, answer)
            }));
        }
        None
    }

    /// With `locate`, a goal and no place yet: slowly on to where there is
    /// room, until it has seen enough to know where it is.
    fn look_about(&self) -> Velocity {
        let Some(Seen::Scan(scan)) = lock(&self.state).seen.clone() else {
            return [0.0; 3];
        };
        let old = self.clock.now() - seconds(&scan.header.stamp) > 0.5;
        let laser = lock(&self.tf).lookup(&self.p.base_frame, &scan.header.frame_id, None);
        let (false, Some((laser, _)), false) = (old, laser, self.tipped()) else {
            return [0.0; 3];
        };
        let (a0, da) = (f64::from(scan.angle_min), f64::from(scan.angle_increment));
        let reach = f64::from(scan.range_max);
        let returns = scan.ranges.iter().enumerate().filter_map(|(i, r)| {
            let (r, a) = (f64::from(*r), laser.flat()[2] + a0 + i as f64 * da);
            let [x, y, _] = laser.flat();
            (r > 0.05 && r < reach).then(|| [x + r * a.cos(), y + r * a.sin()])
        });
        let returns: Vec<_> = returns.collect();
        let mut turning = lock(&self.looking_round);
        let v = about(&returns, self.p.radius, &mut turning);
        let how = &self.p.follow;
        [
            v[0].min(how.max_speed),
            0.0,
            v[2].clamp(-how.max_turn, how.max_turn),
        ]
    }

    /// The odometry's frame on the map, from now on; looked up for whatever
    /// time, it is the latest there is.
    fn put_on_map(&self, [x, y, yaw]: Pose, at: i64) {
        let (z, w) = (0.5 * yaw).sin_cos();
        let place = Transform {
            t: [x, y, 0.0],
            q: [0.0, 0.0, z, w],
        };
        lock(&self.tf).insert(&self.p.map_frame, &self.p.odom_frame, at, place, true);
        lock(&self.state).odom_on_map = Some([x, y, yaw]);
    }

    /// The same, to others.
    fn tell_odom_at(&self, odom_at: Pose, at: i64) {
        if let Some(to) = &self.publish.tf {
            let frames = (&self.p.map_frame, &self.p.odom_frame);
            let transforms = vec![transform_msg(frames, &stamp(at), odom_at)];
            let _ = lock(to).publish(&TFMessage { transforms });
        }
    }

    fn tell_place(&self, [x, y, yaw]: Pose, lost_s: f64, at: &Time) {
        let Some(to) = &self.publish.place else {
            return;
        };
        let mut covariance = vec![0.0; 36];
        let off = sigma(lost_s).powi(2);
        (covariance[0], covariance[7], covariance[35]) = (off, off, 0.0004);
        let msg = geometry::PoseWithCovarianceStamped {
            header: self.header(at.clone()),
            pose: geometry::PoseWithCovariance {
                pose: pose_msg(x, y, yaw),
                covariance,
            },
        };
        let _ = lock(to).publish(&msg);
    }

    /// Whether the robot lies over.
    fn tipped(&self) -> bool {
        lock(&self.attitude).tipped()
    }

    pub fn on_cloud(&self, cloud: PointCloud2) {
        lock(&self.state).seen = Some(Seen::Cloud(Arc::new(cloud)));
        self.scanned.ring();
    }

    pub fn on_odom(&self, m: &r2r::nav_msgs::msg::Odometry) {
        let v = &m.twist.twist.linear;
        let now = self.clock.now();
        let mut st = lock(&self.state);
        st.twist = (v.x, v.y);
        st.turning = m.twist.twist.angular.z;
        st.odom_at = Some(now);
        if self.p.slip_check {
            let at = &m.pose.pose.position;
            if st.odom.len() == 200 {
                st.odom.pop_front();
            }
            st.odom.push_back([seconds(&m.header.stamp), at.x, at.y]);
        }
        let odom_on_map = st.odom_on_map;
        drop(st);
        if self.p.odom_tf && self.p.imu_topic.is_none() {
            let p = &m.pose.pose;
            let pose = [p.position.x, p.position.y, facing_of(&p.orientation)];
            self.tell_moved(pose, &m.header.stamp, odom_on_map, true);
        }
    }

    /// With `imu_topic`: the gyro's turn rate, about the robot's upright axis.
    pub fn on_imu(&self, m: &Imu) {
        let rate = &m.angular_velocity;
        let mounted = lock(&self.tf).lookup(&self.p.base_frame, &m.header.frame_id, None);
        let Some((mounted, _)) = mounted else {
            return;
        };
        let along = |v: &geometry::Vector3| -> [f64; 3] {
            let (v, o) = (mounted.apply([v.x, v.y, v.z]), mounted.t);
            std::array::from_fn(|k| v[k] - o[k])
        };
        let (t, rate) = (seconds(&m.header.stamp), along(rate));
        if self.p.localise {
            lock(&self.attitude).turned(t, rate, along(&m.linear_acceleration));
        }
        let speed = {
            let st = lock(&self.state);
            let fresh = st.odom_at.is_some_and(|at| self.clock.now() - at <= 0.5);
            if fresh && !(self.p.localise && self.tipped()) {
                st.twist
            } else {
                (0.0, 0.0)
            }
        };
        let went = if self.p.localise {
            let yaw = lock(&self.attitude).yaw();
            lock(&self.odometry).faced(t, yaw, speed, ODOMETRY_S)
        } else {
            lock(&self.odometry).turned(t, rate[2], speed, ODOMETRY_S)
        };
        let Some(([x, y, yaw], tell)) = went else {
            return;
        };
        let odom_on_map = lock(&self.state).odom_on_map;
        self.tell_moved([x, y, yaw], &m.header.stamp, odom_on_map, tell);
    }

    /// The robot is at (x, y, yaw) in the odometry's frame; with `tell`, to
    /// others too, and where that frame is on the map.
    fn tell_moved(&self, [x, y, yaw]: Pose, when: &Time, odom_on_map: Option<Pose>, tell: bool) {
        let (z, w) = (0.5 * yaw).sin_cos();
        let place = Transform {
            t: [x, y, 0.0],
            q: [0.0, 0.0, z, w],
        };
        let at = nanos(when);
        lock(&self.tf).insert(&self.p.odom_frame, &self.p.base_frame, at, place, false);
        if let Some(to) = self.publish.tf.as_ref().filter(|_| tell) {
            let frames = (&self.p.odom_frame, &self.p.base_frame);
            let mut transforms = vec![transform_msg(frames, when, [x, y, yaw])];
            if let Some(odom_at) = odom_on_map {
                let frames = (&self.p.map_frame, &self.p.odom_frame);
                transforms.push(transform_msg(frames, when, odom_at));
            }
            let _ = lock(to).publish(&TFMessage { transforms });
        }
    }

    pub fn on_amcl_pose(&self, m: &geometry::PoseWithCovarianceStamped) {
        let c = &m.pose.covariance;
        let (sxx, sxy, syy) = (c[0], c[1], c[7]);
        // The larger eigenvalue of the 2x2 position covariance.
        let root = (0.25 * (sxx - syy).powi(2) + sxy * sxy).max(0.0).sqrt();
        lock(&self.state).loc_sigma = (0.5 * (sxx + syy) + root).max(0.0).sqrt();
    }

    pub fn on_footprint(&self, m: &geometry::Polygon) {
        let outline: Vec<_> = m
            .points
            .iter()
            .map(|p| [f64::from(p.x), f64::from(p.y)])
            .collect();
        let padded = || brain_node::follow::padded(&outline, self.p.footprint_padding);
        lock(&self.state).footprint = (outline.len() >= 3).then(padded);
    }

    pub fn on_goal_pose(&self, m: &geometry::PoseStamped) {
        if self.is_active() {
            if let Some([x, y, yaw]) = self.in_map(m) {
                self.set_goal(Some([x, y]), Some(yaw));
            }
        }
    }

    /// With `slip_check`: wheels turning while the world stands still.
    fn check_slip(&self, scan: Arc<LaserScan>) {
        let t = seconds(&scan.header.stamp);
        let mut scans = lock(&self.scans);
        if scans.len() == 40 {
            scans.pop_front();
        }
        scans.push_back((t, scan.clone()));
        let Some((then, old)) = scans.iter().rev().find(|s| t - s.0 >= 0.5) else {
            return;
        };
        let mut st = lock(&self.state);
        if st.odom.len() < 2 || old.ranges.len() != scan.ranges.len() {
            return;
        }
        let at = |when: f64| {
            let off = |o: &&[f64; 3]| (o[0] - when).abs();
            *st.odom
                .iter()
                .min_by(|a, b| off(a).total_cmp(&off(b)))
                .expect("odometry")
        };
        let (a, b) = (at(*then), at(t));
        let moved = (b[1] - a[1]).hypot(b[2] - a[2]);
        if (a[0] - then).abs() > 0.1 || (b[0] - t).abs() > 0.1 || moved < 0.1 {
            return;
        }
        let both = scan.ranges.iter().zip(&old.ranges);
        let both: Vec<_> = both
            .filter(|(r, o)| r.is_finite() && o.is_finite())
            .collect();
        if both.len() < 30 {
            return;
        }
        let differ = |(r, o): &&(&f32, &f32)| (f64::from(**r) - f64::from(**o)).abs() >= 0.03;
        let changed = both.iter().filter(differ).count() as f64 / both.len() as f64;
        if changed < 0.15 {
            let now = self.clock.now();
            if now >= st.slip_until {
                log_warn!(
                    &self.log,
                    "wheels slipping: odometry moved {moved:.2} m in {:.1} s, {:.0}% of the scan changed: standing a second",
                    t - then,
                    changed * 100.0
                );
            }
            st.slip_until = now + 1.0;
        }
    }

    // --- the map ----------------------------------------------------------

    /// The map's runs, with the keep-out masks' lethal cells (100) as walls.
    pub fn with_keepout(&self, map: &Map) -> Vec<(i8, usize)> {
        let keepout = |f: &Filter| f.mask.clone().filter(|_| f.kind == KEEPOUT);
        let masks: Vec<_> = lock(&self.state)
            .filters
            .iter()
            .filter_map(keepout)
            .collect();
        if masks.is_empty() || map.cells.is_empty() {
            return map.runs.clone();
        }
        let mut cells = map.cells.clone();
        for (k, v) in cells.iter_mut().enumerate() {
            let [x, y] = centre(&map.info, k);
            if masks
                .iter()
                .any(|m| value_at(m, x, y).is_some_and(|v| v >= 100))
            {
                *v = 100;
            }
        }
        runs(&cells)
    }

    /// The lowest speed (m/s) the speed masks allow at (x, y), or it was found
    /// to go at most, if either limits it.
    pub fn speed_cap(&self, x: f64, y: f64) -> Option<f64> {
        let st = lock(&self.state);
        let limit = |f: &Filter| {
            let v = value_at(f.mask.as_ref()?, x, y).filter(|v| *v > 0)?;
            let limit = f64::from(f.base) + f64::from(f.multiplier) * f64::from(v);
            match f.kind {
                SPEED_PERCENT if limit > 0.0 && limit < 100.0 => {
                    Some(self.p.follow.max_speed * limit / 100.0)
                }
                SPEED_ABSOLUTE => Some(limit),
                _ => None,
            }
        };
        let limits = st.filters.iter().filter_map(limit);
        limits.chain(st.top[0]).reduce(f64::min)
    }

    /// The cloud in `base_frame`, held level (a legged robot leans, on stairs
    /// for one), in the height band, one point per `cloud_cell` cell; and
    /// how the body leaned (rise a metre, ahead and to the left). None
    /// without its transform.
    #[allow(clippy::type_complexity)]
    pub fn points(&self, cloud: &PointCloud2) -> Option<(Vec<[f64; 3]>, [f64; 2])> {
        let (tf, lean) = {
            let all = lock(&self.tf);
            let base = &self.p.base_frame;
            let on_map = |at| all.lookup(&self.p.map_frame, base, at);
            let stands = on_map(Some(nanos(&cloud.header.stamp))).or_else(|| on_map(None));
            let level = stands.map_or(Transform::IDENTITY, |(t, _)| t.leaning());
            let up = level.apply([0.0, 0.0, 1.0]);
            let on_it = all.lookup(base, &cloud.header.frame_id, None)?.0;
            (level.after(&on_it), [-up[0] / up[2], -up[1] / up[2]])
        };
        let field = |name: &str| {
            let f = cloud.fields.iter().find(|f| f.name == name)?;
            Some((f.offset as usize, f.datatype))
        };
        let fields = [field("x")?, field("y")?, field("z")?];
        let read = |p: &[u8], (at, kind): (usize, u8)| -> Option<f64> {
            let four = |k: usize| <[u8; 4]>::try_from(p.get(k..k + 4)?).ok();
            let eight = |k: usize| <[u8; 8]>::try_from(p.get(k..k + 8)?).ok();
            let v = match (kind, cloud.is_bigendian) {
                (7, false) => f64::from(f32::from_le_bytes(four(at)?)),
                (7, true) => f64::from(f32::from_be_bytes(four(at)?)),
                (8, false) => f64::from_le_bytes(eight(at)?),
                (8, true) => f64::from_be_bytes(eight(at)?),
                _ => return None,
            };
            (!v.is_nan()).then_some(v)
        };
        let mut taken = std::collections::HashSet::new();
        let mut out = Vec::new();
        let (row, step) = (cloud.row_step as usize, cloud.point_step as usize);
        for j in 0..cloud.height as usize {
            for i in 0..cloud.width as usize {
                let Some(p) = cloud.data.get(j * row + i * step..) else {
                    break;
                };
                let (Some(x), Some(y), Some(z)) =
                    (read(p, fields[0]), read(p, fields[1]), read(p, fields[2]))
                else {
                    continue;
                };
                let p = tf.apply([x, y, z]);
                let cell = p.map(|v| (v / self.p.cloud_cell).floor() as i64);
                if p[2] >= self.p.cloud_z.0 && p[2] <= self.p.cloud_z.1 && taken.insert(cell) {
                    out.push(p);
                }
            }
        }
        Some((out, lean))
    }

    // --- where the robot is, and where it goes ----------------------------

    /// A PoseStamped as (x, y, yaw) in `map_frame`; None without the transform.
    pub fn in_map(&self, m: &geometry::PoseStamped) -> Option<Pose> {
        let pose = [
            m.pose.position.x,
            m.pose.position.y,
            facing_of(&m.pose.orientation),
        ];
        let frame = &m.header.frame_id;
        if frame.is_empty() || *frame == self.p.map_frame {
            return Some(pose);
        }
        let tf = lock(&self.tf).lookup(&self.p.map_frame, frame, None)?.0;
        Some(compose(tf.flat(), pose))
    }

    /// A new goal (or None to stop): any task under way ends.
    pub fn set_goal(&self, goal: Option<[f64; 2]>, yaw: Option<f64>) -> u64 {
        let now = self.clock.now();
        let mut st = lock(&self.state);
        st.goal = goal;
        st.goal_yaw = yaw.filter(|_| self.p.use_goal_yaw);
        st.plan = Arc::default();
        st.facing = Arc::default();
        st.task += 1;
        (st.goal_set_at, st.plan_ok_at) = (now, now);
        st.last_plan_error = None;
        st.following = false;
        st.behaviour = None;
        st.task
    }

    /// The robot in `map_frame`, as TF has it: at `at` (where the scan was
    /// taken) if it can say, else the latest.
    fn raw_pose(&self, at: Option<&Time>) -> Option<Pose> {
        let tf = lock(&self.tf);
        let find = |at| tf.lookup(&self.p.map_frame, &self.p.base_frame, at);
        let found = at
            .and_then(|t| find(Some(nanos(t))))
            .or_else(|| find(None))?;
        Some(found.0.flat())
    }

    /// Where the laser sits on the robot, if TF says.
    pub fn laser_on_robot(&self, frame: &str) -> Option<Pose> {
        let found = lock(&self.tf).lookup(&self.p.base_frame, frame, None)?;
        Some(found.0.flat())
    }

    /// Whether TF can say yet where the robot was at `at`. A scan mostly
    /// comes some 10 ms before its transform; placed by the latest one
    /// instead, it is out by what the robot has turned since.
    pub fn placed(&self, at: &Time) -> bool {
        let (map, base) = (&self.p.map_frame, &self.p.base_frame);
        if self.p.localise && self.p.cloud.is_none() {
            let l = lock(&self.localising);
            if l.tracker.is_some() && l.fitted_at < nanos(at) {
                return false; // it is being fitted
            }
        }
        lock(&self.tf).lookup(map, base, Some(nanos(at))).is_some()
    }

    /// [`Self::raw_pose`]; with `scan_match`, corrected by the last fit of
    /// the scan to the map.
    pub fn pose(&self, at: Option<&Time>) -> Option<Pose> {
        let pose = self.raw_pose(at)?;
        let mut correction = lock(&self.correction);
        if correction.is_some_and(|c| self.clock.now() - c.1 > 2.0) {
            *correction = None;
        }
        Some(correction.map_or(pose, |c| compose(c.0, pose)))
    }

    // --- staying on the map -----------------------------------------------

    /// The latest scan on the map; None with no map, scan or transform yet.
    fn scan_on_map(&self, fitting: &mut Fitting) -> Option<OnMap> {
        let (scan, map) = {
            let st = lock(&self.state);
            let Some(Seen::Scan(scan)) = &st.seen else {
                return None;
            };
            (scan.clone(), st.map.clone()?)
        };
        if !fitting
            .relocaliser
            .as_ref()
            .is_some_and(|r| Arc::ptr_eq(&r.0, &map))
        {
            let i = &map.info;
            let made = Relocaliser::new(
                (0..map.cells.len()).filter(|k| map.cells[*k] >= 65),
                (i.width as usize, i.height as usize),
                f64::from(i.resolution),
                [i.origin.position.x, i.origin.position.y],
            );
            fitting.relocaliser = Some((map, made));
        }
        let t0 = Instant::now();
        while !self.placed(&scan.header.stamp) && t0.elapsed() < TF_WAIT {
            std::thread::sleep(Duration::from_millis(5));
        }
        let laser = lock(&self.tf)
            .lookup(&self.p.base_frame, &scan.header.frame_id, None)?
            .0;
        let pose = self.raw_pose(Some(&scan.header.stamp))?;
        let (a0, da) = (f64::from(scan.angle_min), f64::from(scan.angle_increment));
        let reach = f64::from(scan.range_max).min(3.5);
        Some((
            scan_points(&scan.ranges, a0, da, laser.flat(), reach),
            pose,
            scan,
        ))
    }

    /// With `scan_match`: fit the latest scan to the map near AMCL's pose,
    /// and keep the correction from AMCL's pose to the fit.
    pub fn match_scan(&self) {
        let mut fitting = lock(&self.fitting);
        let Some((pts, pose, _)) = self.scan_on_map(&mut fitting) else {
            return;
        };
        let Some((_, fit)) = &fitting.relocaliser else {
            return;
        };
        if pts.len() < 30 {
            return;
        }
        let (found, share) = fit.search(&pts, pose, 0.25, 0.15);
        if share >= 0.75 && share >= fit.fit(&pts, pose) {
            *lock(&self.correction) = Some((compose(found, inverse(pose)), self.clock.now()));
        }
    }

    /// With `relocalise`: when under 70 % of the scan is within 8 cm of the
    /// map's walls (a shove the odometry did not feel, or wheels turning a
    /// robot someone holds still), the pose within 1 m, at any heading, that
    /// fits best, if 75 % or more of the scan fits it, goes to AMCL as
    /// `/initialpose`, carried on by the odometry over the time the search
    /// took. Checked 4 times a second: held by someone, the pose was seen to
    /// turn 25-85 degrees a second, and to end up 180 degrees out.
    pub fn check_localisation(&self) {
        let mut fitting = lock(&self.fitting);
        if self.clock.now() - fitting.relocalised_at < 0.5 {
            return; // AMCL taking the last one
        }
        let Some((pts, pose, scan)) = self.scan_on_map(&mut fitting) else {
            return;
        };
        let Some((_, fit)) = &fitting.relocaliser else {
            return;
        };
        if pts.len() < 30 {
            return;
        }
        let before = fit.fit(&pts, pose);
        if before >= 0.7 {
            return;
        }
        // Held while its wheels spun, the odometry's heading can have turned
        // right round: look at every heading within a metre.
        let (found, share) = fit.search_wide(&pts, pose);
        if share >= 0.75 && self.send_pose(found, &scan) {
            fitting.relocalised_at = self.clock.now();
            log_warn!(
                &self.log,
                "relocalised: scan on the map {:.0}% -> {:.0}%, moved {:.2} m, {:+.1} deg",
                before * 100.0,
                share * 100.0,
                (found[0] - pose[0]).hypot(found[1] - pose[1]),
                wrap(found[2] - pose[2]).to_degrees()
            );
        }
    }

    /// Hand AMCL `found` (the pose at `scan`'s time) as `/initialpose`.
    fn send_pose(&self, found: Pose, scan: &LaserScan) -> bool {
        // The search takes a while (seconds while the brain plans): carry the
        // pose found for the scan's time on by what the odometry has moved
        // since, and hand AMCL that, as of the odometry's latest.
        let moved = {
            let tf = lock(&self.tf);
            let find = |at| tf.lookup(&self.p.odom_frame, &self.p.base_frame, at);
            find(Some(nanos(&scan.header.stamp))).zip(find(None))
        };
        let (Some((then, latest)), Some(to)) = (moved, &self.publish.initial) else {
            return false; // the scan's time has left the buffer
        };
        let [x, y, yaw] = carried(found, then.0.flat(), latest.0.flat());
        let mut covariance = vec![0.0; 36];
        (covariance[0], covariance[7], covariance[35]) = (0.0025, 0.0025, 0.0009);
        let msg = geometry::PoseWithCovarianceStamped {
            header: self.header(stamp(latest.1)),
            pose: geometry::PoseWithCovariance {
                pose: pose_msg(x, y, yaw),
                covariance,
            },
        };
        lock(to).publish(&msg).is_ok()
    }

    /// With `verify_goal`, standing at the goal: whether AMCL was handed a
    /// pose nearby that the scan fits, as it did not fit where it was (false:
    /// it fits, or there is nothing to check it with); or why not, the error
    /// to abort with.
    pub fn moved_at_goal(&self) -> Result<bool, String> {
        if !self.p.verify_goal || self.p.cloud.is_some() {
            return Ok(false);
        }
        std::thread::sleep(Duration::from_millis(500)); // stand still before looking
        {
            let mut fitting = lock(&self.fitting);
            let Some((pts, pose, scan)) = self.scan_on_map(&mut fitting) else {
                return Ok(false);
            };
            let Some((_, fit)) = &fitting.relocaliser else {
                return Ok(false);
            };
            if pts.len() < 30 {
                let n = pts.len();
                return Err(format!(
                    "the laser sees {n} returns at the goal: knocked over or blocked"
                ));
            }
            let before = fit.fit(&pts, pose);
            if before >= 0.6 {
                return Ok(false);
            }
            let (found, share) = fit.search_wide(&pts, pose);
            let (was, is) = (before * 100.0, share * 100.0);
            if share < 0.75 || !self.send_pose(found, &scan) {
                return Err(format!(
                    "the scan does not fit the map at the goal ({was:.0}%, {is:.0}% nearby): lost or knocked over"
                ));
            }
            fitting.relocalised_at = self.clock.now();
            let away = (found[0] - pose[0]).hypot(found[1] - pose[1]);
            log_warn!(
                &self.log,
                "at the goal the scan fit the map {was:.0}%; relocalised to {is:.0}%, {away:.2} m away"
            );
        }
        std::thread::sleep(Duration::from_secs(1)); // AMCL taking it
        Ok(true)
    }

    // --- following the plan -----------------------------------------------

    /// Nose down by `nod` (rad), to see the floor before its feet.
    pub fn lean(&self, nod: f64) {
        let Some(to) = &self.publish.body else {
            return;
        };
        let (y, w) = (nod / 2.0).sin_cos();
        let orientation = geometry::Quaternion {
            x: 0.0,
            y,
            z: 0.0,
            w,
        };
        let pose = geometry::Pose {
            orientation,
            ..Default::default()
        };
        if let Err(e) = lock(to).publish(&pose) {
            log_warn!(&self.log, "body pose not sent: {e}");
        }
    }

    pub fn command(&self, [vx, vy, wz]: Velocity) {
        if self.p.learn_speed {
            self.learn_speed([vx, vy, wz]);
        }
        let twist = geometry::Twist {
            linear: geometry::Vector3 {
                x: vx,
                y: vy,
                z: 0.0,
            },
            angular: geometry::Vector3 {
                x: 0.0,
                y: 0.0,
                z: wz,
            },
        };
        let sent = match &*lock(&self.publish.cmd) {
            CmdVel::Plain(to) => to.publish(&twist),
            CmdVel::Stamped(to) => to.publish(&geometry::TwistStamped {
                header: Header {
                    stamp: self.clock.stamp(),
                    frame_id: self.p.base_frame.clone(),
                },
                twist,
            }),
        };
        if let Err(e) = sent {
            log_warn!(&self.log, "velocity not sent: {e}");
        }
    }

    /// Told to go at `v`: whether it does, and if not, how fast it goes.
    fn learn_speed(&self, [vx, vy, wz]: Velocity) {
        let mut st = lock(&self.state);
        let now = self.clock.now();
        if vy != 0.0 || !st.odom_at.is_some_and(|at| now - at <= 0.5) {
            return;
        }
        let mut paces = lock(&self.paces);
        // One at a time: turning takes from the wheels' speed ahead.
        let ahead = if wz.abs() < 0.3 { vx } else { 0.0 };
        let turning = if vx.abs() < 0.05 { wz } else { 0.0 };
        if let Some(v) = paces[0].saw(now, ahead, st.twist.0) {
            log_info!(
                &self.log,
                "told to go {:.2} m/s it goes {v:.2}: no faster from now on",
                vx.abs()
            );
            st.top[0] = Some(v);
        }
        if let Some(w) = paces[1].saw(now, turning, st.turning) {
            log_info!(
                &self.log,
                "told to turn {:.2} rad/s it turns {w:.2}: no faster from now on",
                wz.abs()
            );
            st.top[1] = Some(w);
        }
    }

    /// The fastest it turns (rad/s).
    fn max_turn(&self) -> f64 {
        let learnt = lock(&self.state).top[1];
        learnt.map_or(self.p.follow.max_turn, |w| w.min(self.p.follow.max_turn))
    }

    /// 20 times a second: the velocity that follows the plan, or what a
    /// behaviour asks for.
    pub fn control(&self) {
        if !self.is_active() {
            return;
        }
        let (plan, facing, goal, goal_yaw, footprint, behaviour, slip_until, lost, following) = {
            let st = lock(&self.state);
            let what = (st.plan.clone(), st.facing.clone(), st.goal, st.goal_yaw);
            (
                what.0,
                what.1,
                what.2,
                what.3,
                st.footprint.clone(),
                st.behaviour,
                st.slip_until,
                st.lost,
                st.following,
            )
        };
        if let Some(v) = behaviour {
            return self.command(v);
        }
        let now = self.clock.now();
        if now < slip_until {
            return self.command([0.0; 3]); // wheels slipping: stop pushing
        }
        // Lost, it only follows the brain's plan to where it can tell where it
        // is; its goal, or a path it was given, is elsewhere.
        let (goal, goal_yaw) = if lost {
            let to = plan.last().filter(|_| goal.is_some() && !following);
            (to.map(|p| [p[1], p[2]]), None)
        } else {
            (goal, goal_yaw)
        };
        let Some(goal) = goal else {
            return self.command([0.0; 3]);
        };
        let Some(pose) = self.pose(None) else {
            let looks = self.p.localise && self.p.locate;
            return self.command(if looks { self.look_about() } else { [0.0; 3] });
        };
        let task = Task {
            plan: &plan,
            facing: &facing,
            goal,
            goal_yaw,
            footprint: footprint.is_some(),
        };
        let cap = self.speed_cap(pose[0], pose[1]);
        let away = (goal[0] - pose[0]).hypot(goal[1] - pose[1]);
        let looks = self.p.foresee && !lost && !self.p.follow.holonomic && footprint.is_none();
        if looks && !plan.is_empty() && away > self.p.follow.goal_tolerance {
            return self.command(self.foreseen(pose, &plan, now, cap));
        }
        let how = Follow {
            max_turn: self.max_turn(),
            ..self.p.follow
        };
        let v = how.velocity(&task, pose, now, cap, &mut lock(&self.backing));
        self.command(match footprint {
            Some(outline) if self.p.outline_guard && v != [0.0; 3] => {
                self.guarded(&outline, pose, v)
            }
            _ => v,
        });
    }

    /// With `foresee`: the command that does best, played forward.
    fn foreseen(&self, pose: Pose, plan: &[Point], now: f64, cap: Option<f64>) -> Velocity {
        let (moving, people, map) = {
            let st = lock(&self.state);
            // Held by a wall while the wheels spin: as fast as it goes. Not by
            // a person: it is to get away from them at once.
            let wheels = st.twist.0;
            let goes = if st.people.near(pose[0], pose[1]) {
                wheels
            } else {
                (wheels + st.faster).clamp(wheels.min(0.0), wheels.max(0.0))
            };
            let moving = [goes, st.turning];
            (moving, st.people.clone(), st.map.clone())
        };
        let Some(map) = map else {
            return [0.0; 3];
        };
        let mut cells = lock(&self.wall_cells);
        if !cells.as_ref().is_some_and(|w| Arc::ptr_eq(&w.0, &map)) {
            *cells = Some((map.clone(), map.wall_cells()));
        }
        let Some((_, walls)) = cells.as_ref() else {
            return [0.0; 3];
        };
        let how = &self.p.follow;
        let fastest = cap.map_or(how.max_speed, |c| c.min(how.max_speed));
        let robot = Robot {
            slowest: if how.reverse { -fastest } else { 0.0 },
            fastest,
            turn: self.max_turn(),
            accel: self.p.accel,
            turn_accel: self.p.turn_accel,
            radius: self.p.radius,
        };
        let [v, w] = foresee(pose, moving, plan, now, &people, walls, &robot);
        [v, 0.0, w]
    }

    fn guarded(&self, outline: &[[f64; 2]], pose: Pose, v: Velocity) -> Velocity {
        let Some(map) = lock(&self.state).map.clone() else {
            return v;
        };
        let mut walls = lock(&self.walls);
        if !walls.as_ref().is_some_and(|w| Arc::ptr_eq(&w.0, &map)) {
            let cells = map.cells.iter().enumerate().filter(|c| *c.1 >= 50);
            let centres = cells.map(|(k, _)| centre(&map.info, k)).collect();
            *walls = Some((map.clone(), centres));
        }
        let guard = Guard {
            outline,
            walls: walls.as_ref().map_or(&[], |w| &w.1),
            res: f64::from(map.info.resolution),
            margin_m: self.p.outline_margin,
            horizon_s: self.p.outline_horizon_s,
        };
        let (v, what) = guard.check(pose, v);
        let mut st = lock(&self.state);
        st.outline_stops[3] += 1;
        match what {
            Guarded::Kept => {}
            Guarded::Halved => st.outline_stops[0] += 1,
            Guarded::TurnOnly => st.outline_stops[1] += 1,
            Guarded::Escaped => st.outline_stops[2] += 1,
        }
        v
    }
}
