#!/usr/bin/env python3
"""Told a map and a radius and nothing else, does the Rust brain_node drive?

Robots that differ in what they call things and in what they give, none of it
told to the node: it is started as

    brain_node --ros-args -p map:=FILE.yaml -p radius:=0.2

and sent a goal across a map drawn here. No simulator: the robot is moved
here as /cmd_vel says, its laser cast through the map's cells. No initial
pose is given either. Real time, all robots at once.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/ros2/bare_check.py [BRAIN_NODE [NAV_BRAIN]] [--only NAME]
        [--record DIR]   # every other step of each robot, for scripts/bare_video.py

`--nav2 shipped` has Nav2's own bringup drive them instead, two at a time,
with the map, the radius, whether the time is simulated and where the robot
starts, and the rest as `nav2_params.yaml` ships; `--nav2 told` with the
topics, frames and velocity type changed there to the robot's (how many
values that is, it says), and robot_localization's EKF where nobody gives the
odometry's transform.
"""

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from locate_compare import World, compose  # noqa: E402 (next to this file)

STEP, RADIUS, LIMIT_S = 0.05, 0.2, 80.0
START, GOAL = (1.2, 1.2, 0.7), (8.6, 5.2)
USUAL = dict(scan="/scan", odom="/odom", odom_frame="odom", base="base_link", laser="laser", mount=(0.0, 0.0, 0.0),
             tf=True, imu=None, sim=True, stamped=False, top=0.6, late_mount=False, reliable=True, watched=False, base_too=None)
ROBOTS = {
    # As the TurtleBot3, whose names Nav2's parameters have: both frames.
    "usual": dict(base="base_footprint", base_too="base_link"),
    "other names": dict(scan="/front/lidar_scan", odom="/wheels/odometry", odom_frame="wheel_odom", base="chassis",
                        laser="lidar_link", mount=(0.1, 0.05, math.pi), sim=False, stamped=True),
    "no TF, no IMU": dict(tf=False, base="base_footprint", reliable=False),
    "no TF, IMU askew, slow": dict(tf=False, imu="turned", top=0.2),
    "no TF, IMU without gyro": dict(tf=False, imu="no gyro", sim=False),
    "laser on TF late, velocity watched": dict(late_mount=True, stamped=True, watched=True),
}


def draw(folder):
    """10 m x 7 m, two rooms and a door, no two corners alike."""
    res, w, h = 0.05, 200, 140
    wall = np.zeros((h, w), bool)
    wall[:2], wall[-2:], wall[:, :2], wall[:, -2:] = True, True, True, True

    def box(x0, y0, x1, y1):
        wall[int(y0 / res):int(y1 / res), int(x0 / res):int(x1 / res)] = True

    box(4.9, 0, 5.1, 2.6)
    box(4.9, 4.0, 5.1, 7)
    box(2.2, 5.2, 3.4, 5.6)
    box(2.6, 2.0, 2.9, 2.3)
    box(6.4, 1.0, 8.2, 1.4)
    box(7.2, 3.2, 7.5, 3.5)
    box(0, 3.6, 0.8, 4.4)
    path = os.path.join(folder, "rooms.yaml")
    with open(os.path.join(folder, "rooms.pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h) + np.where(wall, 0, 254).astype(np.uint8)[::-1].tobytes())
    with open(path, "w") as f:
        f.write(f"image: rooms.pgm\nmode: trinary\nresolution: {res}\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return path


def nav2(r, path, how, folder):
    """Nav2's bringup for robot `r`, and what it had to be told."""
    import yaml

    params = yaml.safe_load(open("/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml"))
    changed = []

    def tell(at, into):
        for k, v in list(at.items()):
            if isinstance(v, dict):
                tell(v, (*into, k))
                continue
            new = v
            if k == "robot_radius":
                new = RADIUS
            elif how == "told" and isinstance(v, str):
                if v.strip("/") == "scan" and k in ("topic", "scan_topic"):
                    new = r["scan"]
                elif v.strip("/") == "odom":
                    new = r["odom"] if k == "odom_topic" else r["odom_frame"]
                elif v in ("base_link", "base_footprint") and v != r["base_too"]:
                    new = r["base"]
            if new != v and new.strip("/") != str(v).strip("/") if isinstance(new, str) else new != v:
                at[k] = new
                changed.append("/".join((*into, k)))

    del params["loopback_simulator"]  # not run here
    tell(params, ())
    if how == "told" and r["stamped"]:
        for name in ("controller_server", "behavior_server", "velocity_smoother", "collision_monitor", "docking_server"):
            params[name]["ros__parameters"]["enable_stamped_cmd_vel"] = True
            changed.append(f"{name}/enable_stamped_cmd_vel")
    mine = os.path.join(folder, "nav2.yaml")
    with open(mine, "w") as f:
        yaml.safe_dump(params, f)
    ros2 = [sys.executable, shutil.which("ros2")]  # with the Python this runs in
    cmds = [[*ros2, "launch", "nav2_bringup", "bringup_launch.py", f"map:={path}", f"params_file:={mine}",
             f"use_sim_time:={r['sim']}"]]
    if how == "told" and not r["tf"]:
        no = [False] * 15
        ekf = dict(use_sim_time=r["sim"], two_d_mode=True, publish_tf=True, odom_frame=r["odom_frame"], base_link_frame=r["base"],
                   world_frame=r["odom_frame"], odom0=r["odom"], odom0_config=[k in (6, 7, 11) for k in range(15)])
        if r["imu"] == "turned":
            ekf.update(odom0_config=[k in (6, 7) for k in range(15)], imu0="/imu/data", imu0_config=[*no[:11], True, *no[12:]])
        mine = os.path.join(folder, "ekf.yaml")
        with open(mine, "w") as f:
            yaml.safe_dump({"ekf_filter_node": {"ros__parameters": ekf}}, f)
        cmds.append([*ros2, "run", "robot_localization", "ekf_node", "--ros-args", "--params-file", mine])
    return cmds, changed, len(cmds) > 1


def drive(name, path, node, brain, how=None, record=None):
    """One robot, in a process of its own: whether it got there, and how."""
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_msgs.msg import TFMessage

    r = {**USUAL, **ROBOTS[name]}
    world = World(path)
    rclpy.init()
    ros = rclpy.create_node("a_robot")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    clock = ros.create_publisher(Clock, "/clock", 10) if r["sim"] else None
    scans = ros.create_publisher(LaserScan, r["scan"], qos_profile_sensor_data)
    odoms = ros.create_publisher(Odometry, r["odom"], 10 if r["reliable"] else qos_profile_sensor_data)
    imus = ros.create_publisher(Imu, "/imu/data", qos_profile_sensor_data) if r["imu"] else None
    tf = ros.create_publisher(TFMessage, "/tf", 100)
    fixed = ros.create_publisher(TFMessage, "/tf_static", latched)
    goals = ros.create_publisher(PoseStamped, "/goal_pose", 1)
    starts = ros.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    on_map = []
    ros.create_subscription(TFMessage, "/tf", lambda m: on_map.extend(t for t in m.transforms if t.header.frame_id == "map"), 100)
    told = [0.0, 0.0]

    def on_cmd(m):
        t = m.twist if r["stamped"] else m
        told[:] = t.linear.x, t.angular.z

    if r["watched"]:  # a screen or a recorder that takes the other type, from its own process
        code = "import rclpy; from geometry_msgs.msg import Twist; rclpy.init(); n = rclpy.create_node('watcher'); n.create_subscription(Twist, '/cmd_vel', print, 1); rclpy.spin(n)"
        watcher = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ros.create_subscription(TwistStamped if r["stamped"] else Twist, "/cmd_vel", on_cmd, 10)

    def transform(parent, child, at, stamp):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
        t.transform.translation.x, t.transform.translation.y = float(at[0]), float(at[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(at[2] / 2), math.cos(at[2] / 2)
        return t

    mounts = [transform(r["base"], "imu_link", (0, 0, math.pi / 2), ros.get_clock().now().to_msg())]
    if r["base_too"]:
        mounts.append(transform(r["base"], r["base_too"], (0, 0, 0), mounts[0].header.stamp))
    laser = transform(r["base"], r["laser"], r["mount"], mounts[0].header.stamp)
    fixed.publish(TFMessage(transforms=mounts if r["late_mount"] else [*mounts, laser]))

    env = {**os.environ, "RCUTILS_LOGGING_USE_STDOUT": "1"}
    args = ["-p", f"map:={path}", "-p", f"radius:={RADIUS}", *(["-p", f"brain:={brain}"] if brain else [])]
    cmds, extra = [[node, "--ros-args", *args]], ""
    if how:
        cmds, changed, ekf = nav2(r, path, how, tempfile.mkdtemp(dir=os.path.dirname(path)))
        extra = f"; {len(changed)} values changed{' and an EKF set up' if ekf else ''}: {', '.join(changed)}"
    runs = [subprocess.Popen(c, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env, start_new_session=True) for c in cmds]
    run = runs[0]
    log, heard, steps, began_at = [], [], [], time.monotonic()

    def listen():
        for line in run.stdout:
            log.append(line)
            heard.append((round(time.monotonic() - began_at, 2), line.rstrip()))

    reader = threading.Thread(target=listen, daemon=True)
    reader.start()

    rng = np.random.default_rng(1)
    at, odom, v, w, gone, touched, t0 = START, (0.0, 0.0, 0.0), 0.0, 0.0, 0.0, False, time.monotonic()
    began = 1000.0 if r["sim"] else time.time()
    due, k, there, sent, late = t0, 0, False, False, 0.0
    try:
        while time.monotonic() - t0 < (LIMIT_S if how is None else 130.0) and run.poll() is None:
            k += 1
            now = began + k * STEP
            stamp = rclpy.time.Time(nanoseconds=int(now * 1e9)).to_msg()
            aim = max(-r["top"], min(r["top"], told[0]))
            v += max(-STEP, min(STEP, aim - v))
            w += max(-2 * STEP, min(2 * STEP, max(-1.5, min(1.5, told[1])) - w))
            to = compose(at, (v * STEP, 0.0, w * STEP))
            if world.clear(to[0], to[1], 0.12):
                at = to
                gone += abs(v) * STEP
            else:
                touched = True
            odom = compose(odom, (1.01 * v * STEP, 0.0, 1.01 * w * STEP))
            if record and k % 2 == 0:
                steps.append(dict(t=round(time.monotonic() - t0, 2), at=[round(float(q), 3) for q in at]))
                if on_map:
                    m = on_map[-1].transform
                    said = compose((m.translation.x, m.translation.y, 2 * math.atan2(m.rotation.z, m.rotation.w)), odom)
                    steps[-1]["said"] = [round(float(q), 3) for q in said]
            if clock:
                clock.publish(Clock(clock=stamp))
            m = Odometry(child_frame_id=r["base"])
            m.header.frame_id, m.header.stamp = r["odom_frame"], stamp
            p = transform("", "", odom, stamp).transform
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.orientation = odom[0], odom[1], p.rotation
            m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
            odoms.publish(m)
            if r["tf"]:
                tf.publish(TFMessage(transforms=[transform(r["odom_frame"], r["base"], odom, stamp)]))
            if imus:
                m = Imu()
                m.header.frame_id, m.header.stamp = "imu_link", stamp
                m.linear_acceleration.z = 9.81
                if r["imu"] == "no gyro":
                    m.angular_velocity_covariance[0] = -1.0
                else:
                    m.angular_velocity.z = w
                imus.publish(m)
            if k % 3 == 0:
                m = LaserScan(angle_min=0.0, angle_max=math.radians(359), angle_increment=math.radians(1), range_min=0.1, range_max=6.0)
                m.header.frame_id, m.header.stamp = r["laser"], stamp
                m.ranges = world.scan(compose(at, r["mount"]), 6.0, (), rng).astype(np.float32).tolist()
                scans.publish(m)
                if steps:
                    steps[-1]["scan"] = [round(q, 2) if q < 6.0 else None for q in m.ranges]
            if r["late_mount"] and (k > 200 if how else any("where the laser sits" in line for line in log)):
                r["late_mount"] = False
                fixed.publish(TFMessage(transforms=[*mounts, laser]))
            if how and k % 60 == 0 and not on_map and starts.get_subscription_count():
                p = PoseWithCovarianceStamped()
                p.header.frame_id, p.header.stamp = "map", stamp
                p.pose.pose.position.x, p.pose.pose.position.y = START[0], START[1]
                p.pose.pose.orientation = transform("", "", START, stamp).transform.rotation
                p.pose.covariance[0] = p.pose.covariance[7] = 0.25
                p.pose.covariance[35] = 0.07
                starts.publish(p)
            if how and k % 60 == 30 and on_map and gone < 0.05:
                sent = False  # not taken up yet
            if k % 20 == 0 and not sent and (not how or on_map) and goals.get_subscription_count() and (how or any("map: " in line for line in log)):
                sent = True
                g = PoseStamped()
                g.header.frame_id = "map"
                g.pose.position.x, g.pose.position.y, g.pose.orientation.w = *GOAL, 1.0
                goals.publish(g)
            there = math.hypot(at[0] - GOAL[0], at[1] - GOAL[1]) < 0.35 and abs(v) < 0.02 and told[0] == 0.0
            if there:
                break
            due += STEP
            # On a busy computer the robot waits, as if it all took longer: it
            # does not rush on over what it was last told to catch up.
            behind = max(time.monotonic() - due, 0.0)
            due, late = due + behind, late + behind
            if not r["sim"]:
                began += behind
            rclpy.spin_once(ros, timeout_sec=0)
            while (left := due - time.monotonic()) > 0:
                rclpy.spin_once(ros, timeout_sec=left)
    finally:
        for q in runs:
            if q.poll() is None:
                os.killpg(q.pid, signal.SIGINT)
        for q in runs:
            try:
                q.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(q.pid, signal.SIGKILL)
        if r["watched"]:
            watcher.terminate()
        reader.join(2)
    said = "".join(log)
    if record:
        os.makedirs(record, exist_ok=True)
        out = dict(name=name, who=f"nav2 {how}" if how else "brain", there=there, touched=touched, mount=r["mount"], goal=GOAL, steps=steps, log=heard)
        json.dump(out, open(os.path.join(record, f"{how or 'brain'}_{list(ROBOTS).index(name)}.json"), "w"))
        for f in ("rooms.yaml", "rooms.pgm"):
            shutil.copy(os.path.join(os.path.dirname(path), f), record)
    good = there and not touched and gone < 10.0  # the way is 8.6 m; seeing people who are not there, it goes round them
    if how:
        print(f"{'there' if good else 'NOT there'}  {name}: {'' if there else f'at {at[0]:.1f}, {at[1]:.1f} '}"
              f"in {time.monotonic() - t0:.0f} s, {gone:.1f} m{', touched a wall' if touched else ''}{extra}", flush=True)
        if "BARE_LOG" in os.environ:
            open(os.path.join(os.environ["BARE_LOG"], f"{how}_{name.replace(' ', '_')}.log"), "w").write(said)
        return good
    if ROBOTS[name].get("late_mount"):
        good &= "where the laser sits" in said
    if r["top"] < 0.3:
        good &= f"it goes {r['top']:.2f}" in said
    print(f"{'PASS' if good else 'FAIL'}  {name}: {'there' if there else f'at {at[0]:.1f}, {at[1]:.1f}'} "
          f"in {time.monotonic() - t0:.0f} s, {gone:.1f} m{', touched a wall' if touched else ''}"
          f"{f' (the computer {late:.1f} s behind)' if late > 1 else ''}", flush=True)
    for line in log:
        if any(s in line for s in (("found", "waiting", "it goes", "it turns", "does not fit", "people tracked") if good else ("",))):
            print("      " + line.split("]: ", 1)[-1].rstrip(), flush=True)
    return good


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("node", nargs="?", default=os.path.join(HERE, "../../ros2/brain_node/target/release/brain_node"))
    p.add_argument("brain", nargs="?", default="", help="nav_brain; by default where the node finds it")
    p.add_argument("--only", choices=ROBOTS)
    p.add_argument("--nav2", choices=("shipped", "told"))
    p.add_argument("--record")
    a = p.parse_args()
    if a.only and "BARE_MAP" in os.environ:
        sys.exit(not drive(a.only, os.environ["BARE_MAP"], a.node, a.brain, a.nav2, a.record))
    with tempfile.TemporaryDirectory() as tmp:
        path = draw(tmp)
        domain = int(os.environ.get("ROS_DOMAIN_ID", 20))

        def one(k, name):
            cmd = [sys.executable, os.path.abspath(__file__), os.path.abspath(a.node), *([os.path.abspath(a.brain)] if a.brain else []),
                   "--only", name, *(["--nav2", a.nav2] if a.nav2 else []),
                   *(["--record", os.path.abspath(a.record)] if a.record else [])]
            return subprocess.run(cmd, env={**os.environ, "BARE_MAP": path, "ROS_DOMAIN_ID": str(domain + k)}).returncode

        names = [(k, n) for k, n in enumerate(ROBOTS) if a.only in (None, n)]
        with ThreadPoolExecutor(2 if a.nav2 else 3) as pool:
            failed = any(list(pool.map(lambda x: one(*x), names)))
    sys.exit(failed and not a.nav2)


if __name__ == "__main__":
    main()
