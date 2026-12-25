//! What the robot tells about itself: with only a map and the robot's size
//! given (`radius` or `footprint`, no `brain_args`), the topics, the frames,
//! the clock and who gives the odometry's transform are looked up here
//! instead of asked for. A parameter given all the same is kept to.

use brain_node::tf::{Buffer, Transform};
use futures::{FutureExt, Stream, StreamExt};
use r2r::geometry_msgs::msg::{Twist, TwistStamped};
use r2r::nav_msgs::msg::Odometry;
use r2r::sensor_msgs::msg::{Imu, LaserScan};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::{log_info, log_warn, QosProfile, WrappedTypesupport};
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

/// How often to see what topics there are.
const LOOK: Duration = Duration::from_millis(250);
/// Listened for this long once the robot speaks, to hear who else does.
const LISTEN: Duration = Duration::from_millis(2000);
/// A listener meets a new publisher within this.
const MEET: Duration = Duration::from_millis(1000);
/// Still missing something: said this often.
const SAY: Duration = Duration::from_secs(5);

/// What the parameters said all the same, empty where they did not.
#[derive(Default)]
pub struct Given {
    pub base_frame: String,
    pub odom_frame: String,
    pub scan_topic: String,
    pub odom_topic: String,
    pub cmd_vel_topic: String,
    /// The map comes from a file.
    pub map: bool,
}

pub struct Found {
    pub scan_topic: String,
    pub odom_topic: String,
    /// Where nobody gives TF `odom_frame` -> `base_frame` and there is one.
    pub imu_topic: String,
    /// Nor an IMU to make it with: from the odometry's own pose.
    pub odom_tf: bool,
    pub odom_frame: String,
    pub base_frame: String,
    /// Somebody takes its velocity as a TwistStamped.
    pub stamped_cmd_vel: bool,
    pub sim_time: bool,
}

type Heard<M> = BTreeMap<String, (Box<dyn Stream<Item = M> + Unpin>, Option<M>)>;

/// Listen to those of `topics` that are of type `kind`, and keep the first
/// message of each.
fn hear<M: WrappedTypesupport + 'static>(
    ros: &mut r2r::Node,
    topics: &BTreeSet<(String, String)>,
    (kind, only): (&str, &str),
    heard: &mut Heard<M>,
) -> r2r::Result<()> {
    for (topic, _) in topics.iter().filter(|t| t.1 == kind) {
        if !heard.contains_key(topic) && (only.is_empty() || topic == only) {
            let from = ros.subscribe::<M>(topic, QosProfile::sensor_data())?;
            heard.insert(topic.clone(), (Box::new(from), None));
        }
    }
    for (from, first) in heard.values_mut() {
        while let Some(Some(m)) = from.next().now_or_never() {
            first.get_or_insert(m);
        }
    }
    Ok(())
}

/// The topic that has spoken, the usual one before others.
fn chosen<'a, M>(heard: &'a Heard<M>, usual: &str) -> Option<(&'a String, &'a M)> {
    let mut spoken = heard
        .iter()
        .filter_map(|(topic, (_, m))| Some((topic, m.as_ref()?)));
    let first = spoken.clone().next();
    spoken.find(|s| s.0 == usual).or(first)
}

fn or(given: &str, found: &str) -> String {
    let found = found.trim_start_matches('/');
    if given.is_empty() { found } else { given }.to_owned()
}

/// Whether anybody listens to `topic` as an `M`: who listens to it as
/// something else does not count as a listener.
fn heard_as<M: WrappedTypesupport + 'static>(
    ros: &mut r2r::Node,
    topic: &str,
) -> r2r::Result<bool> {
    let to = ros.create_publisher::<M>(topic, QosProfile::default())?;
    let since = Instant::now();
    let mut heard = false;
    while !heard && since.elapsed() < MEET {
        std::thread::sleep(Duration::from_millis(20));
        heard = to.get_inter_process_subscription_count()? > 0;
    }
    ros.destroy_publisher(to);
    Ok(heard)
}

/// Waits until the robot has said all it takes, telling the log what is
/// missing and what would bring it.
pub fn look(context: r2r::Context, log: &str, given: &Given) -> r2r::Result<Found> {
    let mut ros = r2r::Node::create(context, "space_time_brain_setup", "")?;
    let many = || QosProfile::default().keep_last(100);
    let mut moving = ros.subscribe::<TFMessage>("/tf", many())?;
    let mut fixed = ros.subscribe::<TFMessage>("/tf_static", many().transient_local())?;
    let mut scans = Heard::<LaserScan>::new();
    let mut odoms = Heard::<Odometry>::new();
    let mut imus = Heard::<Imu>::new();
    let (mut tf, mut children) = (Buffer::default(), BTreeSet::new());
    let (mut looked, mut since, mut said) = (None::<Instant>, None, Instant::now());
    let mut topics = BTreeSet::new();
    // r2r 0.9.7 reads a topic's second type and on from the topics after it,
    // in the order of their names: let there be some after any that count.
    let mut last = Vec::new();
    for k in 0..4 {
        let name = format!("/zzz_space_time_brain_{k}");
        last.push(ros.create_publisher::<r2r::std_msgs::msg::Empty>(&name, many())?);
    }
    loop {
        if looked.is_none_or(|t| t.elapsed() >= LOOK) {
            looked = Some(Instant::now());
            for (topic, kinds) in ros.get_topic_names_and_types()? {
                topics.extend(kinds.into_iter().take(1).map(|k| (topic.clone(), k)));
            }
        }
        ros.spin_once(Duration::from_millis(5));
        hear(
            &mut ros,
            &topics,
            ("sensor_msgs/msg/LaserScan", &given.scan_topic),
            &mut scans,
        )?;
        hear(
            &mut ros,
            &topics,
            ("nav_msgs/msg/Odometry", &given.odom_topic),
            &mut odoms,
        )?;
        hear(&mut ros, &topics, ("sensor_msgs/msg/Imu", ""), &mut imus)?;
        let mut take = |m: TFMessage, fixed: bool| {
            for t in m.transforms {
                let (o, q) = (&t.transform.translation, &t.transform.rotation);
                let place = Transform {
                    t: [o.x, o.y, o.z],
                    q: [q.x, q.y, q.z, q.w],
                };
                let (parent, child) = (&t.header.frame_id, &t.child_frame_id);
                tf.insert(parent, child, 0, place, true);
                if !fixed {
                    children.insert(child.trim_start_matches('/').to_owned());
                }
            }
        };
        while let Some(Some(m)) = moving.next().now_or_never() {
            take(m, false);
        }
        while let Some(Some(m)) = fixed.next().now_or_never() {
            take(m, true);
        }

        let (scan, odom) = (chosen(&scans, "/scan"), chosen(&odoms, "/odom"));
        let base = odom.map(|o| or(&given.base_frame, &o.1.child_frame_id));
        let base = base.filter(|b| !b.is_empty());
        let laser = scan.map(|s| s.1.header.frame_id.clone());
        let placed = |frame: &str| {
            let base = base.as_ref()?;
            tf.lookup(base, frame, None)
        };
        let mounted = laser.as_ref().is_some_and(|l| placed(l).is_some());
        let mapped = given.map || !ros.get_publishers_info_by_topic("/map", false)?.is_empty();
        if let (Some((scan, _)), Some((odom, o)), Some(base), true, true) =
            (scan, odom, &base, mounted, mapped)
        {
            if since.get_or_insert_with(Instant::now).elapsed() < LISTEN {
                continue;
            }
            let theirs = children.contains(base);
            let usable = |(topic, (_, m)): (&String, &(_, Option<Imu>))| {
                let m = m.as_ref()?;
                // -1: a sensor that says it feels no turning.
                let turns = m.angular_velocity_covariance.first() != Some(&-1.0);
                (turns && placed(&m.header.frame_id).is_some()).then(|| topic.clone())
            };
            let imu = imus.iter().filter(|_| !theirs).find_map(usable);
            let topic = &given.cmd_vel_topic;
            let plain = heard_as::<Twist>(&mut ros, topic)?;
            let stamped = heard_as::<TwistStamped>(&mut ros, topic)?;
            let found = Found {
                scan_topic: scan.clone(),
                odom_topic: odom.clone(),
                odom_tf: !theirs && imu.is_none(),
                imu_topic: imu.unwrap_or_default(),
                odom_frame: or(&given.odom_frame, &o.header.frame_id),
                base_frame: base.clone(),
                stamped_cmd_vel: stamped,
                sim_time: !ros
                    .get_publishers_info_by_topic("/clock", false)?
                    .is_empty(),
            };
            match (plain, stamped) {
                (true, true) => log_warn!(
                    log,
                    "{} is listened to as a Twist and as a TwistStamped: given as the latter (-p stamped_cmd_vel:=false for the former)",
                    given.cmd_vel_topic
                ),
                (false, false) => log_warn!(
                    log,
                    "nobody listens to {} yet: taken to be a Twist",
                    given.cmd_vel_topic
                ),
                _ => {}
            }
            log_info!(
                log,
                "found: laser {}, odometry {} ({} -> {}, {}), {} on {}, {}",
                found.scan_topic,
                found.odom_topic,
                found.odom_frame,
                found.base_frame,
                match (theirs, found.imu_topic.as_str()) {
                    (true, _) => "on TF already".to_owned(),
                    (_, "") => "given on TF here".to_owned(),
                    (_, imu) => format!("given on TF here, with the gyro of {imu}"),
                },
                if stamped { "TwistStamped" } else { "Twist" },
                given.cmd_vel_topic,
                if found.sim_time {
                    "simulated time"
                } else {
                    "the system's time"
                },
            );
            for p in last {
                ros.destroy_publisher(p);
            }
            return Ok(found);
        }
        if said.elapsed() >= SAY {
            said = Instant::now();
            let mut missing = Vec::new();
            if scan.is_none() {
                missing
                    .push("a laser's scan (sensor_msgs/LaserScan): is its driver running?".into());
            }
            if odom.is_none() {
                missing.push(
                    "the wheels' odometry (nav_msgs/Odometry): is the base's driver running?"
                        .into(),
                );
            } else if base.is_none() {
                missing.push(
                    "the robot's frame: the odometry has no child_frame_id; say -p base_frame:=..."
                        .into(),
                );
            }
            if let (Some(base), Some(laser), false) = (&base, &laser, mounted) {
                missing.push(format!(
                    "where the laser sits, TF {base} -> {laser}: is robot_state_publisher running? Or: ros2 run tf2_ros static_transform_publisher --frame-id {base} --child-frame-id {laser} --x ... --yaw ..."
                ));
            }
            if !mapped {
                missing.push("a map: say -p map:=FILE.yaml, or publish /map".into());
            }
            log_warn!(log, "waiting for {}", missing.join("; "));
        }
    }
}
