//! The brain (`examples/nav_brain.rs`) on ROS 2 in Nav2's place:
//! `scripts/ros2/brain_node.py` in Rust, for its memory. It takes the same
//! parameters and topics and answers the same actions; that script's
//! docstring describes them.
//!
//! ```sh
//! source /opt/ros/jazzy/setup.bash
//! cargo build --release --manifest-path ros2/brain_node/Cargo.toml
//! ros2/brain_node/target/release/brain_node --ros-args -p use_sim_time:=true \
//!     -p brain:=target/release/examples/nav_brain -p brain_args:="--limits 1,0,0,1.5"
//! ```
//!
//! Or say only the map and the robot's radius (m), and it finds out the rest
//! ([`found`]): `brain_node --ros-args -p map:=FILE.yaml -p radius:=0.22`.

mod actions;
mod brain;
mod found;
mod lifecycle;
mod node;
mod params;

use actions::Poll;
use futures::{FutureExt, Stream, StreamExt};
use node::{CmdVel, Node, Publishers};
use params::Params;
use r2r::geometry_msgs::msg as geometry;
use r2r::nav_msgs::msg::{OccupancyGrid, Odometry};
use r2r::sensor_msgs::msg::{Imu, LaserScan, PointCloud2};
use r2r::tf2_msgs::msg::TFMessage;
use r2r::{log_error, log_info, QosProfile, WrappedTypesupport};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const CONTROL_S: f64 = 0.05;
const TICK: Duration = Duration::from_millis(10);
/// Spins a tick at most, while messages keep coming.
const SPINS: usize = 10;
/// Goals, the map, services and parameters are looked for every so many ticks.
const SELDOM: usize = 4;

fn latched() -> QosProfile {
    QosProfile::default()
        .keep_last(1)
        .transient_local()
        .reliable()
}

/// Hand each message of `topic` to `take`.
fn listen<M: WrappedTypesupport + 'static>(
    ros: &mut r2r::Node,
    node: &Arc<Node>,
    topic: &str,
    qos: QosProfile,
    take: impl Fn(&Node, M) + 'static,
) -> r2r::Result<Poll> {
    let node = node.clone();
    Ok(each(ros.subscribe::<M>(topic, qos)?, move |m| {
        take(&node, m)
    }))
}

fn each<M: 'static>(
    mut from: impl Stream<Item = M> + Unpin + 'static,
    take: impl Fn(M) + 'static,
) -> Poll {
    Box::new(move || {
        let mut any = false;
        while let Some(Some(m)) = from.next().now_or_never() {
            take(m);
            any = true;
        }
        any
    })
}

fn publishers(ros: &mut r2r::Node, p: &Params) -> r2r::Result<Publishers> {
    let qos = QosProfile::default;
    let cmd = if p.stamped_cmd_vel {
        CmdVel::Stamped(ros.create_publisher(&p.cmd_vel_topic, qos())?)
    } else {
        CmdVel::Plain(ros.create_publisher(&p.cmd_vel_topic, qos())?)
    };
    let tf = match (&p.imu_topic, p.localise || p.odom_tf) {
        (Some(_), _) | (_, true) => Some(Mutex::new(
            ros.create_publisher("/tf", qos().keep_last(100))?,
        )),
        _ => None,
    };
    let place = if p.localise {
        Some(Mutex::new(ros.create_publisher("amcl_pose", latched())?))
    } else {
        None
    };
    let initial = if p.fits_scans() {
        Some(Mutex::new(ros.create_publisher("/initialpose", qos())?))
    } else {
        None
    };
    let map = if p.map.is_some() {
        Some(Mutex::new(ros.create_publisher("/map", latched())?))
    } else {
        None
    };
    let body = if p.brain_args.iter().any(|a| a == "--nod") {
        Some(Mutex::new(ros.create_publisher("body_pose", qos())?))
    } else {
        None
    };
    Ok(Publishers {
        cmd: Mutex::new(cmd),
        body,
        plan: Mutex::new(ros.create_publisher("/plan", qos())?),
        people: Mutex::new(ros.create_publisher("/people", qos())?),
        footprint: Mutex::new(ros.create_publisher("published_footprint", qos())?),
        tf,
        map,
        initial,
        place,
    })
}

/// The costmap filters' mask topics found and not yet listened to.
type NewMasks = Rc<RefCell<Vec<String>>>;

/// What tells where the robot is and what it sees, many times a second.
fn sensors(ros: &mut r2r::Node, node: &Arc<Node>) -> r2r::Result<Vec<Poll>> {
    let many = QosProfile::default().keep_last(100);
    let mut polls = vec![
        listen(ros, node, "/tf", many, |n, m: TFMessage| {
            n.on_tf(&m.transforms, false)
        })?,
        listen(
            ros,
            node,
            &node.p.odom_topic,
            // Best effort too hears whoever publishes, reliably or not.
            if node.p.learn_speed {
                QosProfile::sensor_data()
            } else {
                QosProfile::default()
            },
            |n, m: Odometry| n.on_odom(&m),
        )?,
    ];
    if node.p.use_sim_time {
        let qos = QosProfile::sensor_data().keep_last(1);
        let mut clock = listen(
            ros,
            node,
            "/clock",
            qos,
            |n, m: r2r::rosgraph_msgs::msg::Clock| n.on_clock(&m.clock),
        )?;
        polls.push(Box::new(move || {
            clock();
            false // the latest is all there is
        }));
    }
    // Best effort, as laser drivers and pointcloud_to_laserscan publish.
    let sensor = QosProfile::sensor_data();
    polls.push(match &node.p.cloud {
        Some(topic) => listen(ros, node, topic, sensor, |n, m: PointCloud2| n.on_cloud(m))?,
        None => listen(ros, node, &node.p.scan_topic, sensor, |n, m: LaserScan| {
            n.on_scan(m)
        })?,
    });
    if let Some(topic) = &node.p.imu_topic {
        let qos = QosProfile::sensor_data().keep_last(50);
        polls.push(listen(ros, node, topic, qos, |n, m: Imu| n.on_imu(&m))?);
    }
    Ok(polls)
}

fn subscriptions(
    ros: &mut r2r::Node,
    node: &Arc<Node>,
    masks: &NewMasks,
) -> r2r::Result<Vec<Poll>> {
    let qos = QosProfile::default;
    let many = || QosProfile::default().keep_last(100);
    let mut polls = vec![
        listen(
            ros,
            node,
            "/tf_static",
            many().transient_local(),
            |n, m: TFMessage| n.on_tf(&m.transforms, true),
        )?,
        listen(
            ros,
            node,
            "/goal_pose",
            qos(),
            |n, m: geometry::PoseStamped| n.on_goal_pose(&m),
        )?,
        listen(ros, node, "footprint", qos(), |n, m: geometry::Polygon| {
            n.on_footprint(&m)
        })?,
    ];
    if node.p.map.is_none() {
        polls.push(listen(ros, node, "/map", latched(), Node::on_map)?);
    }
    if node.p.localisation_padding > 0.0 {
        polls.push(listen(
            ros,
            node,
            "amcl_pose",
            qos(),
            |n, m: geometry::PoseWithCovarianceStamped| {
                n.on_amcl_pose(&m);
            },
        )?);
    }
    if node.p.localise {
        polls.push(listen(
            ros,
            node,
            "/initialpose",
            qos(),
            |n, m: geometry::PoseWithCovarianceStamped| n.on_initial_pose(&m),
        )?);
    }
    for topic in &node.p.filter_info_topics {
        let masks = masks.clone();
        polls.push(listen(
            ros,
            node,
            topic,
            latched(),
            move |n, m: r2r::nav2_msgs::msg::CostmapFilterInfo| {
                if n.on_filter_info(&m) {
                    masks.borrow_mut().push(m.filter_mask_topic);
                }
            },
        )?);
    }
    Ok(polls)
}

/// Run `what` every `period` s of ROS time, on a thread of its own.
fn every(node: &Arc<Node>, period: f64, what: fn(&Node)) {
    let node = node.clone();
    std::thread::spawn(move || {
        let mut last = node.clock.now();
        loop {
            std::thread::sleep(Duration::from_millis(10));
            let now = node.clock.now();
            if now - last >= period || now < last {
                last = now;
                what(&node);
            }
        }
    });
}

/// Hand on all that has come for `ros`.
fn take(ros: &mut r2r::Node, polls: &mut [Poll]) {
    for _ in 0..SPINS {
        ros.spin_once(Duration::ZERO); // at most one message of each
        if !polls.iter_mut().fold(false, |any, poll| poll() | any) {
            break;
        }
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let context = r2r::Context::create()?;
    let mut ros = r2r::Node::create(context.clone(), "space_time_brain", "")?;
    // A spin looks at all a node has, some thirty things with the actions'
    // and services': what comes all the time has a node of its own.
    let mut sensing = r2r::Node::create(context.clone(), "space_time_brain_sensors", "")?;
    let found = match params::to_find(&ros) {
        Some(given) => Some(found::look(context, ros.logger(), &given)?),
        None => None,
    };
    let params = Params::read(&ros, found.as_ref())?;
    let publish = publishers(&mut ros, &params)?;
    let node = Arc::new(Node::new(params, ros.logger().to_owned(), publish));

    let mut sensed = sensors(&mut sensing, &node)?;
    let masks = NewMasks::default();
    let mut polls = subscriptions(&mut ros, &node, &masks)?;
    polls.extend(actions::servers(&mut ros, &node)?);
    polls.extend(lifecycle::servers(&mut ros, &node)?);
    let (parameters, _changes) = ros.make_parameter_handler()?;
    let mut parameters = std::pin::pin!(parameters);
    // r2r listens to /clock too, for clocks of its own that nothing here reads.
    ros.get_time_source().disable_sim_time();
    if node.p.cloud.is_none() && node.p.relocalise {
        every(&node, 0.25, Node::check_localisation);
    }
    if node.p.cloud.is_none() && node.p.scan_match {
        every(&node, 0.2, Node::match_scan);
    }

    if let Some(map) = node.map_from_file()? {
        let (w, h) = (map.info.width, map.info.height);
        log_info!(&node.log, "map: {w} x {h} cells");
        node.on_map(map);
    }
    let mut told_map = false;

    let mut next = node.clock.now();
    let mut tick = Instant::now();
    for ticks in 0.. {
        // Not woken by each message: what has come, every 10 ms. A spin costs
        // the same for one message as for one of every topic, and a
        // simulation's /clock alone has hundreds a second.
        std::thread::sleep(TICK.saturating_sub(tick.elapsed()));
        tick = Instant::now();
        take(&mut sensing, &mut sensed);
        if ticks % SELDOM == 0 {
            take(&mut ros, &mut polls);
            let _ = parameters.as_mut().now_or_never();
            told_map = told_map || node.told_map();
        }
        if node.p.localise {
            node.localise();
        }
        for topic in masks.take() {
            let mask = topic.clone();
            polls.push(listen(
                &mut ros,
                &node,
                &topic,
                latched(),
                move |n, m: OccupancyGrid| {
                    n.on_mask(&mask, m);
                },
            )?);
        }
        let now = node.clock.now();
        if now >= next || next > now + 2.0 * CONTROL_S {
            node.control();
            next = f64::max(next + CONTROL_S, now).min(now + CONTROL_S);
        }
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        log_error!("space_time_brain", "{e}");
        eprintln!("brain_node: {e}");
        std::process::exit(1);
    }
}
