//! What the ROS-free parts work out, one JSON case a line in and one answer a
//! line out, for `scripts/ros2/brain_node_check.py` to hold against
//! `brain_node.py`'s.

use brain_node::follow::{Follow, Guard, Task};
use brain_node::foresee::{foresee, People, Robot, Walls};
use brain_node::relocalise::{scan_points, Relocaliser};
use serde::de::DeserializeOwned;
use serde_json::{json, Value};

fn get<T: DeserializeOwned>(v: &Value, key: &str) -> T {
    serde_json::from_value(v[key].clone()).unwrap_or_else(|e| panic!("{key}: {e}"))
}

fn follow(v: &Value) -> Value {
    let flag = |k: &str| get::<bool>(v, k);
    let number = |k: &str| get::<f64>(v, k);
    let how = Follow {
        kp: number("kp"),
        holonomic: flag("holonomic"),
        max_speed: number("max_speed"),
        max_turn: number("max_turn"),
        goal_tolerance: number("goal_tol"),
        yaw_goal_tolerance: number("yaw_tol"),
        pre_turn: flag("pre_turn"),
        lookahead_s: number("lookahead_s"),
        tight_follow: flag("tight_follow"),
        reverse: flag("reverse"),
    };
    let (plan, facing): (Vec<[f64; 3]>, Vec<f64>) = (get(v, "plan"), get(v, "facing"));
    let outline: Option<Vec<[f64; 2]>> = get(v, "outline");
    let task = Task {
        plan: &plan,
        facing: &facing,
        goal: get(v, "goal"),
        goal_yaw: get(v, "goal_yaw"),
        footprint: outline.is_some(),
    };
    let mut backing = flag("backing");
    let pose = get(v, "pose");
    let mut velocity = how.velocity(&task, pose, number("t"), get(v, "cap"), &mut backing);
    if let (Some(outline), true) = (&outline, velocity != [0.0; 3]) {
        let guard = Guard {
            outline,
            walls: &get::<Vec<[f64; 2]>>(v, "walls"),
            res: 0.05,
            margin_m: 0.05,
            horizon_s: 0.6,
        };
        velocity = guard.check(pose, velocity).0;
    }
    json!({ "velocity": velocity, "backing": backing })
}

fn ahead(v: &Value) -> Value {
    let number = |k: &str| get::<f64>(v, k);
    let people = People {
        seen: number("seen"),
        at: get(v, "people"),
    };
    let walls = Walls {
        cells: get(v, "walls"),
        width: get(v, "width"),
        resolution: 0.05,
        origin: get(v, "origin"),
    };
    let robot = Robot {
        slowest: number("slowest"),
        fastest: number("fastest"),
        turn: number("turn"),
        accel: number("accel"),
        turn_accel: number("turn_accel"),
        radius: number("radius"),
    };
    let plan: Vec<[f64; 3]> = get(v, "plan");
    let (pose, moving) = (get(v, "pose"), get(v, "moving"));
    json!(foresee(
        pose,
        moving,
        &plan,
        number("t"),
        &people,
        &walls,
        &robot
    ))
}

fn fit(v: &Value) -> Value {
    let walls: Vec<usize> = get(v, "walls");
    let size: (usize, usize) = get(v, "size");
    let map = Relocaliser::new(
        |k| walls.binary_search(&k).is_ok(),
        size,
        0.05,
        get(v, "origin"),
    );
    let ranges: Vec<Option<f32>> = get(v, "ranges");
    let ranges: Vec<f32> = ranges
        .into_iter()
        .map(|r| r.unwrap_or(f32::INFINITY))
        .collect();
    let points = scan_points(&ranges, 0.0, get(v, "increment"), get(v, "laser"), 3.5);
    let pose = get(v, "pose");
    json!({
        "points": points.len(),
        "fit": map.fit(&points, pose),
        "near": map.search(&points, pose, 0.25, 0.15),
        "wide": map.search_wide(&points, pose),
    })
}

fn main() {
    for line in std::io::stdin().lines() {
        let v: Value = serde_json::from_str(&line.expect("stdin")).expect("json");
        println!(
            "{}",
            match v["kind"].as_str() {
                Some("fit") => fit(&v),
                Some("ahead") => ahead(&v),
                _ => follow(&v),
            }
        );
    }
}
