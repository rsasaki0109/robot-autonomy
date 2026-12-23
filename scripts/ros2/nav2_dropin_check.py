#!/usr/bin/env python3
"""Drive `brain_node.py` the way Nav2 is driven, and check it answers as
Nav2 does.

Starts the THÖR simulator of `scripts/nav2_thor.py` (an empty room: the
interface is under test here, not the crowd), `brain_node.py` with
`autostart:=false`, Nav2's own `lifecycle_manager` (managing the brain and
Nav2's `waypoint_follower`) and then, through Nav2's unmodified
`nav2_simple_commander.BasicNavigator`:

1. waits until the lifecycle manager has the brain active
   (`waitUntilNav2Active`);
2. `goToPose` with a heading: SUCCEEDED, there and facing that way, with
   Nav2's feedback;
3. a goal given in `base_link`, moved into the map by TF;
4. `cancelTask` half way: CANCELED, and the robot stops;
5. `goThroughPoses`: passes each pose;
6. `followWaypoints`, through Nav2's own waypoint_follower (which sends
   NavigateToPose goals): SUCCEEDED, no waypoint missed;
7. a goal inside a wall: FAILED, with ComputePathToPose's GOAL_OCCUPIED;
8. the lifecycle manager pauses the navigation: a goal is rejected; it
   resumes it: a goal succeeds; then Nav2's other servers: `getPath`
   (ComputePathToPose, and GOAL_OCCUPIED into a wall), `followPath` along
   that path, `spin`, `backup`, `driveOnHeading`, and a spin past its time
   allowance (TIMEOUT);
9. an obstacle appears 0.45 m in front of the moving robot: Nav2's
   collision_monitor, between the brain (`cmd_vel_topic:=cmd_vel_smoothed`)
   and the robot, stops it, and the goal is still reached once it is gone;
10. a keep-out zone (Nav2's costmap filter format: a mask from Nav2's
    map_server, announced by its costmap_filter_info_server) across the
    way: the robot goes round it;
11. a speed zone (30 %, the same way): the robot keeps to it once inside
    (as Nav2's speed filter, the limit holds where the robot is, so it
    enters at its speed and slows within a control step), and goes faster
    elsewhere.

    python3.12 scripts/ros2/nav2_dropin_check.py THOR_EXPORT.json \\
        target/release/examples/nav_brain [OUT.txt]

THOR_EXPORT.json is a `thor_crossing --export` file (its first room is
used). Prints, and with OUT writes, one line per check. With
BRAIN_NODE=ros2/brain_node/target/release/brain_node in the environment,
the node under test is the Rust one.
"""

import functools
import math
import os
import signal
import tempfile
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROS2 = ["/usr/bin/python3.12", "/opt/ros/jazzy/bin/ros2"]


def run_sim(export):
    """The simulator, stepping an empty room until killed."""
    import json

    sys.path.insert(0, os.path.dirname(HERE))
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    import nav2_thor

    data = json.load(open(export))
    first = data["crossings"][0]
    rclpy.init()
    sim = nav2_thor.Sim()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(sim)
    threading.Thread(target=ex.spin, daemon=True).start()
    sim.pose = [float(first["start"][0]), float(first["start"][1]), 0.0]
    sim.set_map(data["experiments"][first["exp"]])
    from geometry_msgs.msg import PoseArray

    obstacles = []

    def on_obstacles(msg):
        obstacles[:] = [[p.position.x, p.position.y] for p in msg.poses]

    sim.create_subscription(PoseArray, "/dropin/obstacles", on_obstacles, 10)
    while rclpy.ok():
        sim.step([list(o) for o in obstacles])


# The zones (map frame, m): x0, x1, y0, y1.
KEEPOUT = (0.6, 1.4, 2.6, 4.2)
SPEED = (3.6, 5.0, 2.6, 4.4)
SPEED_PERCENT = 30


def write_mask(path, zone, value):
    """A 0.1 m mask over the THÖR room, `value` in `zone`, 0 elsewhere, for
    Nav2's map_server in raw mode (pixel value = cell value)."""
    import numpy as np

    origin, res, w, h = (-6.4, -7.2), 0.1, 140, 172
    img = np.zeros((h, w), dtype=np.uint8)
    xs = origin[0] + (np.arange(w) + 0.5) * res
    ys = origin[1] + (np.arange(h) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    img[(gx >= zone[0]) & (gx <= zone[1]) & (gy >= zone[2]) & (gy <= zone[3])] = value
    with open(path + ".pgm", "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        f.write(img[::-1].tobytes())  # first row of an image is the top
    with open(path + ".yaml", "w") as f:
        f.write(
            f"image: {os.path.basename(path)}.pgm\nmode: raw\nresolution: {res}\n"
            f"origin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
        )
    return path + ".yaml"


MONITOR = """collision_monitor:
  ros__parameters:
    use_sim_time: true
    base_frame_id: base_footprint
    odom_frame_id: odom
    cmd_vel_in_topic: cmd_vel_smoothed
    cmd_vel_out_topic: cmd_vel
    transform_tolerance: 0.5
    source_timeout: 2.0
    stop_pub_timeout: 2.0
    polygons: ["PolygonStop"]
    PolygonStop:
      type: polygon
      points: "[[0.5, 0.2], [0.5, -0.2], [0.15, -0.2], [0.15, 0.2]]"
      action_type: stop
      min_points: 3
      visualize: false
      enabled: true
    observation_sources: ["scan"]
    scan:
      type: scan
      topic: /scan
      enabled: true
"""


def main():
    export, brain = sys.argv[1], os.path.abspath(sys.argv[2])
    out_path = sys.argv[3] if len(sys.argv) > 3 else None
    if os.environ.get("DROPIN_ROLE") == "sim":
        run_sim(export)
        return
    env = dict(os.environ, DROPIN_ROLE="sim")
    rust = os.environ.get("BRAIN_NODE")
    brain_node = [os.path.abspath(rust)] if rust else [sys.executable, os.path.join(HERE, "brain_node.py")]
    tmp = tempfile.mkdtemp(prefix="dropin_")
    keepout_yaml = write_mask(os.path.join(tmp, "keepout"), KEEPOUT, 100)
    speed_yaml = write_mask(os.path.join(tmp, "speed"), SPEED, SPEED_PERCENT)
    monitor_yaml = os.path.join(tmp, "monitor.yaml")
    open(monitor_yaml, "w").write(MONITOR)
    managed = [
        "keepout_mask_server", "keepout_filter_info_server", "speed_mask_server", "speed_filter_info_server",
        "collision_monitor", "space_time_brain", "waypoint_follower",
    ]
    # Each in its own process group, so that stopping it also stops what
    # `ros2 run` started.
    popen = functools.partial(subprocess.Popen, start_new_session=True)
    procs = [
        popen([sys.executable, __file__, export, brain], env=env),
        popen(
            [*brain_node, "--ros-args",
             "-p", "use_sim_time:=true", "-p", f"brain:={brain}",
             "-p", "brain_args:=--limits 1,0,0,1.5", "-p", "autostart:=false",
             "-p", "cmd_vel_topic:=cmd_vel_smoothed",
             "-p", "filter_info_topics:=/keepout_filter_info,/speed_filter_info"]
        ),
        *[
            popen(
                ROS2 + ["run", "nav2_map_server", "map_server", "--ros-args", "-r", f"__node:={kind}_mask_server",
                        "-p", "use_sim_time:=true", "-p", f"yaml_filename:={yaml}",
                        "-p", f"topic_name:=/{kind}_filter_mask", "-p", "frame_id:=map"]
            )
            for kind, yaml in (("keepout", keepout_yaml), ("speed", speed_yaml))
        ],
        *[
            popen(
                ROS2 + ["run", "nav2_map_server", "costmap_filter_info_server", "--ros-args",
                        "-r", f"__node:={kind}_filter_info_server", "-p", "use_sim_time:=true",
                        "-p", f"type:={kind_type}", "-p", f"filter_info_topic:=/{kind}_filter_info",
                        "-p", f"mask_topic:=/{kind}_filter_mask", "-p", "base:=0.0", "-p", "multiplier:=1.0"]
            )
            for kind, kind_type in (("keepout", 0), ("speed", 1))
        ],
        popen(
            ROS2 + ["run", "nav2_collision_monitor", "collision_monitor", "--ros-args",
                    "--params-file", monitor_yaml]
        ),
        popen(
            ROS2 + ["run", "nav2_waypoint_follower", "waypoint_follower", "--ros-args",
                    "-p", "use_sim_time:=true"]
        ),
        popen(
            ROS2 + ["run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args",
                    "-r", "__node:=lifecycle_manager_navigation",
                    "-p", "use_sim_time:=true", "-p", "autostart:=true", "-p", "bond_timeout:=0.0",
                    "-p", f"node_names:={managed!r}"]
        ),
    ]
    lines = []
    try:
        checks(lines)
    finally:
        for p in procs:
            os.killpg(p.pid, signal.SIGTERM)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
    text = "\n".join(lines) + "\n"
    print(text, end="")
    if out_path:
        open(out_path, "w").write(text)
    sys.exit(0 if all(line.startswith("PASS") for line in lines if line[:4] in ("PASS", "FAIL")) else 1)


def checks(lines):
    import rclpy
    from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import ComputePathToPose, Spin
    from nav2_msgs.srv import ManageLifecycleNodes
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    from nav_msgs.msg import Odometry

    rclpy.init()
    nav = BasicNavigator()
    odom = {}

    def on_odom(msg):
        p = msg.pose.pose
        odom["x"], odom["y"] = p.position.x, p.position.y
        q = p.orientation
        odom["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        odom["v"] = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        odom["w"] = msg.twist.twist.angular.z
        for k in watch:
            watch[k] = min(watch[k], math.hypot(odom["x"] - k[0], odom["y"] - k[1]))

    watch = {}  # (x, y) -> nearest the robot came
    nav.create_subscription(Odometry, "/odom", on_odom, 10)
    cmds = {"brain": None, "robot": None}
    nav.create_subscription(Twist, "/cmd_vel_smoothed", lambda m: cmds.__setitem__("brain", m.linear.x), 10)
    nav.create_subscription(Twist, "/cmd_vel", lambda m: cmds.__setitem__("robot", m.linear.x), 10)
    obstacle_pub = nav.create_publisher(PoseArray, "/dropin/obstacles", 10)
    track = []  # (x, y, v) while recording

    def record(msg):
        if recording:
            track.append((msg.pose.pose.position.x, msg.pose.pose.position.y,
                          math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)))

    recording = False
    nav.create_subscription(Odometry, "/odom", record, 10)

    def check(name, ok, detail=""):
        lines.append(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  ({detail})" if detail else ""))
        print(lines[-1], flush=True)

    def pose(x, y, yaw=0.0, frame="map"):
        p = PoseStamped()
        p.header.frame_id = frame
        p.header.stamp = nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def wait_task(limit_s=90.0):
        feedback = []
        t0 = time.time()
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb is not None:
                feedback.append(fb)
            if time.time() - t0 > limit_s:
                nav.cancelTask()
                break
            rclpy.spin_once(nav, timeout_sec=0.05)
        return nav.getResult(), feedback

    def spin_for(s):
        t0 = time.time()
        while time.time() - t0 < s:
            rclpy.spin_once(nav, timeout_sec=0.05)

    def wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    # 1. The lifecycle manager brings the brain up.
    t0 = time.time()
    nav.waitUntilNav2Active(navigator="space_time_brain", localizer="robot_localization")
    state = nav.create_client(GetState, "space_time_brain/get_state")
    fut = state.call_async(GetState.Request())
    rclpy.spin_until_future_complete(nav, fut)
    check("lifecycle manager activates the brain (waitUntilNav2Active)",
          fut.result().current_state.label == "active", f"{time.time() - t0:.0f} s")
    spin_for(3.0)

    # 2. goToPose with a heading.
    gx, gy, gyaw = 2.0, 1.0, math.pi / 2
    nav.goToPose(pose(gx, gy, gyaw))
    result, fb = wait_task()
    d = math.hypot(odom["x"] - gx, odom["y"] - gy)
    e = abs(wrap(odom["yaw"] - gyaw))
    check("goToPose: SUCCEEDED", result == TaskResult.SUCCEEDED, str(result))
    check("goToPose: at the goal, facing its heading", d <= 0.25 and e <= 0.3, f"{d:.2f} m, {math.degrees(e):.0f} deg off")
    dist = [f.distance_remaining for f in fb]
    nav_t = [f.navigation_time.sec + f.navigation_time.nanosec * 1e-9 for f in fb]
    eta = [f.estimated_time_remaining.sec + f.estimated_time_remaining.nanosec * 1e-9 for f in fb]
    ok = len(fb) > 10 and dist[0] > dist[-1] and nav_t[-1] > nav_t[0] and max(eta) > 0 and fb[-1].current_pose.header.frame_id == "map"
    check("goToPose: feedback (pose, time, time left, distance left)", ok,
          f"{len(fb)} messages; distance {dist[0]:.1f} -> {dist[-1]:.1f} m, time left at first {eta[0]:.1f} s, took {nav_t[-1]:.1f} s" if fb else "none")

    # 3. A goal in base_link: 1.5 m ahead of the robot.
    sx, sy, syaw = odom["x"], odom["y"], odom["yaw"]
    tx, ty = sx + 1.5 * math.cos(syaw), sy + 1.5 * math.sin(syaw)
    nav.goToPose(pose(1.5, 0.0, 0.0, frame="base_link"))
    result, _ = wait_task()
    d = math.hypot(odom["x"] - tx, odom["y"] - ty)
    check("goal in base_link reached where TF puts it in the map", result == TaskResult.SUCCEEDED and d <= 0.3,
          f"{result}, {d:.2f} m from ({tx:.1f}, {ty:.1f})")

    # 4. Cancel half way.
    nav.goToPose(pose(-2.0, -3.0, 0.0))
    spin_for(3.0)
    moving = odom["v"]
    nav.cancelTask()
    result, _ = wait_task(10.0)
    spin_for(1.5)
    check("cancelTask: CANCELED and the robot stops", result == TaskResult.CANCELED and moving > 0.1 and odom["v"] < 0.05 and abs(odom["w"]) < 0.05,
          f"{result}; {moving:.2f} m/s before, {odom['v']:.2f} m/s after")

    # 5. goThroughPoses.
    pts = [(0.0, -2.0), (2.5, -1.0), (1.0, 2.0)]
    watch.clear()
    watch.update({p: math.inf for p in pts})
    nav.goThroughPoses([pose(x, y, 0.0) for x, y in pts])
    result, fb = wait_task(120.0)
    near = [watch[p] for p in pts]
    # (getFeedback can still hold the last task's NavigateToPose feedback)
    remaining = sorted({f.number_of_poses_remaining for f in fb if hasattr(f, "number_of_poses_remaining")}, reverse=True)
    check("goThroughPoses: SUCCEEDED, passing each pose", result == TaskResult.SUCCEEDED and max(near[:-1]) <= 0.5 and near[-1] <= 0.25,
          f"{result}; nearest {', '.join(f'{n:.2f}' for n in near)} m; poses remaining {remaining}")

    # 6. followWaypoints through Nav2's waypoint_follower.
    pts = [(-1.5, 0.5), (0.5, -1.5), (3.0, 2.0)]
    watch.clear()
    watch.update({p: math.inf for p in pts})
    nav.followWaypoints([pose(x, y, 0.0) for x, y in pts])
    result, _ = wait_task(150.0)
    missed = list(nav.result_future.result().result.missed_waypoints)
    near = [watch[p] for p in pts]
    check("followWaypoints (Nav2's waypoint_follower): SUCCEEDED, none missed",
          result == TaskResult.SUCCEEDED and not missed and max(near) <= 0.3,
          f"{result}; missed {len(missed)}; nearest {', '.join(f'{n:.2f}' for n in near)} m")

    # 7. A goal inside a wall.
    t0 = time.time()
    nav.goToPose(pose(-6.0, -7.0, 0.0))
    result, _ = wait_task(60.0)
    r = nav.result_future.result().result
    check("goal inside a wall: FAILED with GOAL_OCCUPIED",
          result == TaskResult.FAILED and r.error_code == ComputePathToPose.Result.GOAL_OCCUPIED,
          f"{result}, error {r.error_code} '{r.error_msg}', after {time.time() - t0:.0f} s")

    # 8. Pause and resume through the lifecycle manager.
    manage = nav.create_client(ManageLifecycleNodes, "lifecycle_manager_navigation/manage_nodes")
    manage.wait_for_service(timeout_sec=10.0)

    def command(c):
        req = ManageLifecycleNodes.Request()
        req.command = c
        f = manage.call_async(req)
        rclpy.spin_until_future_complete(nav, f, timeout_sec=30.0)
        return f.result() is not None and f.result().success

    paused = command(ManageLifecycleNodes.Request.PAUSE)
    accepted = nav.goToPose(pose(0.0, 0.0, 0.0))
    if accepted:
        wait_task(30.0)
    check("paused by the lifecycle manager: goals rejected", paused and not accepted, f"pause {paused}, accepted {accepted}")
    resumed = command(ManageLifecycleNodes.Request.RESUME)
    spin_for(3.0)
    nav.goToPose(pose(0.0, 0.0, 0.0))
    result, _ = wait_task()
    check("resumed: a goal succeeds", resumed and result == TaskResult.SUCCEEDED, f"resume {resumed}, {result}")

    # 8b. Nav2's planner, controller and behaviour servers, from (0, 0).
    goal = (-2.0, -2.0)
    t0 = time.time()
    path = nav.getPath(PoseStamped(), pose(*goal), use_start=False)
    n = 0 if path is None else len(path.poses)
    ends = math.inf if not n else math.hypot(path.poses[-1].pose.position.x - goal[0], path.poses[-1].pose.position.y - goal[1])
    starts = math.inf if not n else math.hypot(path.poses[0].pose.position.x - odom["x"], path.poses[0].pose.position.y - odom["y"])
    check("getPath (ComputePathToPose): a path from the robot to the goal",
          n > 1 and ends <= 0.25 and starts <= 0.3,
          f"{n} poses, starts {starts:.2f} m from the robot, ends {ends:.2f} m from the goal, {time.time() - t0:.1f} s")
    r = nav._getPathImpl(PoseStamped(), pose(-6.0, -7.0), use_start=False)
    check("getPath into a wall: GOAL_OCCUPIED", r is not None and r.error_code == ComputePathToPose.Result.GOAL_OCCUPIED,
          "no result" if r is None else f"error {r.error_code} '{r.error_msg}'")
    if path is not None:
        nav.followPath(path)
        result, feedback = wait_task()
        d = math.hypot(odom["x"] - goal[0], odom["y"] - goal[1])
        check("followPath (FollowPath): follows it to its end, with feedback",
              result == TaskResult.SUCCEEDED and d <= 0.3 and len(feedback) > 0,
              f"{result}, {d:.2f} m off, {len(feedback)} feedback")
    else:
        check("followPath (FollowPath): follows it to its end, with feedback", False, "no path to follow")
    spin_for(1.0)
    yaw0 = odom["yaw"]
    nav.spin(spin_dist=1.57, time_allowance=15)
    result, _ = wait_task(30.0)
    spin_for(1.0)
    turned = wrap(odom["yaw"] - yaw0)
    check("spin 90 deg: SUCCEEDED, turned that much", result == TaskResult.SUCCEEDED and abs(turned - 1.57) <= 0.15,
          f"{result}, turned {math.degrees(turned):.0f} deg")
    x0, y0, yaw0 = odom["x"], odom["y"], odom["yaw"]
    nav.backup(backup_dist=0.3, backup_speed=0.15, time_allowance=15)
    result, _ = wait_task(30.0)
    spin_for(1.0)
    along = (odom["x"] - x0) * math.cos(yaw0) + (odom["y"] - y0) * math.sin(yaw0)
    check("backup 0.3 m: SUCCEEDED, backed up that far", result == TaskResult.SUCCEEDED and -0.4 <= along <= -0.28,
          f"{result}, moved {along:+.2f} m along its heading")
    x0, y0, yaw0 = odom["x"], odom["y"], odom["yaw"]
    nav.driveOnHeading(dist=0.3, speed=0.15, time_allowance=15)
    result, _ = wait_task(30.0)
    spin_for(1.0)
    along = (odom["x"] - x0) * math.cos(yaw0) + (odom["y"] - y0) * math.sin(yaw0)
    check("driveOnHeading 0.3 m: SUCCEEDED, drove that far", result == TaskResult.SUCCEEDED and 0.28 <= along <= 0.4,
          f"{result}, moved {along:+.2f} m along its heading")
    nav.spin(spin_dist=6.0, time_allowance=1)
    result, _ = wait_task(30.0)
    r = nav.result_future.result().result
    check("spin past its time allowance: FAILED with TIMEOUT", result == TaskResult.FAILED and r.error_code == Spin.Result.TIMEOUT,
          f"{result}, error {r.error_code} '{r.error_msg}'")
    spin_for(1.0)

    # 9. Something appears 0.7 m ahead (its near side 0.45 m, inside the
    # monitor's stop zone, which reaches 0.5 m) of the moving robot.
    nav.goToPose(pose(-3.0, -3.0, 0.0))
    t0 = time.time()
    while odom.get("v", 0.0) < 0.3 and time.time() - t0 < 20:
        rclpy.spin_once(nav, timeout_sec=0.05)
    speed_then = odom["v"]
    ox = odom["x"] + 0.7 * math.cos(odom["yaw"])
    oy = odom["y"] + 0.7 * math.sin(odom["yaw"])
    msg = PoseArray()
    msg.poses.append(Pose())
    msg.poses[0].position.x, msg.poses[0].position.y = ox, oy
    brain_fwd = robot_fwd = 0
    nearest = math.inf
    t0 = time.time()
    while time.time() - t0 < 3.0:
        obstacle_pub.publish(msg)
        rclpy.spin_once(nav, timeout_sec=0.05)
        nearest = min(nearest, math.hypot(odom["x"] - ox, odom["y"] - oy))
        if time.time() - t0 > 0.5:  # once the monitor has a scan with it
            brain_fwd += (cmds["brain"] or 0.0) > 0.01
            robot_fwd += (cmds["robot"] or 0.0) > 0.01
    obstacle_pub.publish(PoseArray())
    spin_for(0.5)
    obstacle_pub.publish(PoseArray())
    result, _ = wait_task()
    check("collision_monitor between brain and robot: stops it short of an obstacle in front",
          robot_fwd == 0 and nearest > 0.5 and result == TaskResult.SUCCEEDED,
          f"appeared 0.45 m ahead at {speed_then:.2f} m/s; forward commands passed {robot_fwd}"
          f" (the brain sent {brain_fwd}); nearest centre {nearest:.2f} m"
          f" (touching at 0.50); then {result}")

    # 10. A keep-out zone across the way.
    nav.goToPose(pose(-0.6, 3.4, 0.0))
    wait_task()
    track.clear()
    recording = True
    nav.goToPose(pose(3.0, 3.4, 0.0))
    result, _ = wait_task()
    recording = False
    x0, x1, y0, y1 = KEEPOUT

    def into(x, y):  # how far the robot's centre is inside the zone (m), < 0 outside
        return min(x - x0, x1 - x, y - y0, y1 - y)

    deepest = max(into(x, y) for x, y, _ in track)
    check("keep-out zone (Nav2's filter mask): goes round it", result == TaskResult.SUCCEEDED and deepest < 0.0,
          f"{result}; closest to the zone {-deepest:.2f} m outside" if deepest < 0 else f"{result}; {deepest:.2f} m inside")

    # 11. A 30 % speed zone.
    track.clear()
    recording = True
    nav.goToPose(pose(5.8, 3.4, 0.0))
    result, _ = wait_task()
    recording = False
    x0, x1, y0, y1 = SPEED
    cap = SPEED_PERCENT / 100 * 1.0

    def depth(x, y):  # how far inside the zone (m), < 0 outside
        return min(x - x0, x1 - x, y - y0, y1 - y)

    inside = [(depth(x, y), v) for x, y, v in track if depth(x, y) >= 0.0]
    over = [d for d, v in inside if v > cap + 0.02]
    deep = sorted(v for d, v in inside if d >= 0.3)
    outside = [v for x, y, v in track if depth(x, y) < -0.3]
    ok = (result == TaskResult.SUCCEEDED and deep and max(deep) <= cap + 0.02
          and max(over, default=0.0) < 0.3 and outside and max(outside) > 0.6)
    check("speed zone (30 % of 1 m/s, Nav2's filter mask): keeps to it once inside", ok,
          f"{result}; over the limit only within {max(over, default=0.0):.2f} m of the edge;"
          f" deeper than 0.3 m fastest {max(deep, default=0):.2f}, median {deep[len(deep) // 2] if deep else 0:.2f} m/s"
          f" ({len(deep)} samples); {max(outside, default=0):.2f} m/s outside")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
