#!/usr/bin/env python3
"""Nav2 and `brain_node.py` on Nav2's own TurtleBot3 Gazebo simulation,
under the same conditions.

Each run starts Gazebo (headless) with the TB3 sandbox world, the waffle,
Nav2's map, map_server and AMCL from `nav2_bringup`, and either

- `nav2`: Nav2 itself, `tb3_simulation_launch.py headless:=True
  use_rviz:=False` with its default parameters (MPPI, `vx_max` 0.5 m/s,
  velocity smoother, collision monitor), or
- `brain`: `tb3_brain.launch.py` (the same sim and localization, the brain
  in place of Nav2's navigation, at most 0.5 m/s and 1.9 rad/s as MPPI);

then, through Nav2's `BasicNavigator`, sets AMCL's initial pose where the
robot is spawned and sends the same goals one after another with
`goToPose`. Per goal it measures: the result, the sim time taken, the path
length and how far from the goal it stopped (where the robot really is,
Gazebo's pose of it: `tb3_robot.py`; `believed_off_m` is AMCL's), and the
nearest the laser saw anything (m, a measure of clearance). Both
navigators drive `tb3_robot.py`'s waffle (Nav2's gets it as `robot_sdf`).

There are no people in this world: this is the static baseline, where Nav2
is on home ground.

    python3.12 scripts/ros2/tb3_compare.py nav2 OUT.jsonl
    python3.12 scripts/ros2/tb3_compare.py brain OUT.jsonl --brain target/release/examples/nav_brain \\
        [--brain-args "..."] [reverse:=false imu:=false ...]

Without `--brain-args` the brain gets `tb3_brain.launch.py`'s defaults;
`name:=value` arguments go to that launch file. The earlier results here
were run with `--brain-args "--radius 0.25 --speed 0.5 --cell 0.1 --gate
0.5 --accel 0.3 --confirm 3 --wall-margin 0.15"` and, until the defaults
changed, `reverse:=false imu:=false`.
    python3.12 scripts/ros2/tb3_compare.py report nav2=A.jsonl brain=B.jsonl

`--people` walks `tb3_people.py`'s people about (`--give-way M`: people
who stand while the robot is within M m in front of them). `--slots`
drives to the gaps between the pillars instead (for footprints).
"""

import json
import math
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROS2 = ["/usr/bin/python3.12", "/opt/ros/jazzy/bin/ros2"]
START = (-2.0, -0.5)
# With people (`--people`): the four corners, off the lanes they walk
# (0.95 m or more), so that every leg crosses a lane and no robot waits
# in one at its goal.
PEOPLE_GOALS = [(1.5, -1.6, 0.0), (1.5, 1.6, 1.57), (-1.5, 1.6, 3.14), (-1.6, -1.5, -1.57), (1.5, -1.6, 0.0)]
# `--slots`: the gaps between the pillars, which hold a 0.8 m x 0.3 m load
# only along the gap (0.20 m of room; 0.15 m at the last), for footprints.
# Each heading is the opposite of the way the shortest path comes in, so a
# robot that drives in nose first must turn round in the gap: it should back
# in, or turn before it.
SLOT_GOALS = [(-0.55, 0.0, -1.57), (0.0, 0.55, 3.14), (0.55, 0.0, 1.57), (0.0, -0.55, 0.0), (-0.55, 1.1, -1.57)]
GOALS = [(1.8, 0.5, 0.0), (0.5, 1.8, 1.57), (-0.5, -1.8, -1.57), (-1.8, 0.5, 3.14), (0.55, -0.55, 0.0)]


def walls():
    """The occupied cells of Nav2's TB3 map, as their centres (m)."""
    import numpy as np
    import yaml
    from PIL import Image

    import tb3_scene

    path = tb3_scene.map_yaml()
    d = os.path.dirname(path)
    meta = yaml.safe_load(open(path))
    im = np.array(Image.open(os.path.join(d, meta["image"])))[::-1]
    res, origin = meta["resolution"], meta["origin"]
    ij = np.argwhere(im < 100)
    return np.stack([ij[:, 1] * res + origin[0] + res / 2, ij[:, 0] * res + origin[1] + res / 2], 1), res


def wall_distance(trace):
    """The nearest the robot's centre came to the map's walls (m, to a
    cell's edge): clearance by ground the laser does not see the same way
    from every heading."""
    import numpy as np

    if not trace:
        return math.nan
    cells, res = WALLS if WALLS else walls()
    pts = np.array(trace[::5] + [trace[-1]])
    d = np.min(np.hypot(pts[:, None, 0] - cells[None, :, 0], pts[:, None, 1] - cells[None, :, 1]), 1)
    return float(d.min() - res / 2)


WALLS = None
# Robot (Nav2's robot_radius for the waffle, 0.22 m) and person (0.2 m)
# centres nearer than this are touching.
CONTACT_M = 0.42


def drive(mode, out, with_people=False, corners=False, slots=False):
    import rclpy
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    from rclpy.time import Time
    from geometry_msgs.msg import PoseArray
    from std_msgs.msg import Empty
    from sensor_msgs.msg import LaserScan

    from geometry_msgs.msg import Pose, PoseWithCovarianceStamped

    import tb3_robot

    # Where the robot really is (Gazebo's pose of it), for scoring.
    bridge = subprocess.Popen(["/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
                               f"{tb3_robot.TRUTH_TOPIC}@geometry_msgs/msg/Pose[gz.msgs.Pose"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    nav = BasicNavigator()
    real = {"pose": None, "tilt": 0.0}

    def on_real(m):
        q = m.orientation
        real["pose"] = (m.position.x, m.position.y,
                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        # How far the robot leans (deg): knocked over, its laser sees the floor.
        lean = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        real["tilt"] = max(real["tilt"], lean)

    nav.create_subscription(Pose, tb3_robot.TRUTH_TOPIC, on_real, 10)
    tf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf, nav)
    near = {"m": math.inf}
    dump = open(out + ".tracks", "w") if os.environ.get("TB3_DUMP") else None
    people = {"frames": 0, "seen": []}
    # AMCL's standard deviation of position (m, the larger axis), for the dump.
    amcl = {"sigma": None}
    # Where the robot really is and when, by the wall clock (scripts/memory_video.py).
    way = open(out + ".trace", "w") if os.environ.get("TB3_TRACE") else None

    def on_amcl(m):
        c = m.pose.covariance
        big = 0.5 * (c[0] + c[7]) + math.sqrt(max(0.0, 0.25 * (c[0] - c[7]) ** 2 + c[1] * c[1]))
        amcl["sigma"] = round(math.sqrt(max(0.0, big)), 4)

    nav.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl, 10)

    def on_scan(msg):
        if dump is not None and len(people.get("scans", [])) % 1 == 0:
            p = where_yaw()
            try:
                o = tf.lookup_transform("odom", "base_footprint", Time()).transform
                odom = (o.translation.x, o.translation.y)
            except Exception:  # noqa: BLE001
                odom = None
            dump.write(json.dumps({"scan_t": round(sim_now(), 2), "robot": p, "real": real["pose"], "odom": odom,
                                   "amcl_sigma": amcl["sigma"],
                                   "truth": truth["people"],
                                   "a0": msg.angle_min, "da": msg.angle_increment,
                                   "r": [round(x, 3) if math.isfinite(x) else None for x in msg.ranges]}) + "\n")
        r = [(x, k) for k, x in enumerate(msg.ranges) if math.isfinite(x) and x > msg.range_min]
        if r and min(r)[0] < near["m"]:
            near["m"], k = min(r)
            # Where the robot was, and which way (in its frame) the return was.
            p = real["pose"]
            near["at"] = None if p is None else [round(p[0], 2), round(p[1], 2), round(p[2], 2),
                                                 round(msg.angle_min + k * msg.angle_increment, 2)]

    nav.create_subscription(LaserScan, "/scan", on_scan, 10)

    def on_people(msg):
        if dump is not None:
            dump.write(json.dumps({"t": round(sim_now(), 2), "robot": where_yaw(), "real": real["pose"],
                                   "truth": truth["people"],
                                   "cmd": cmd["in"], "out": cmd["out"], "plan": cmd["plan"],
                                   "tracks": [(round(p.position.x, 2), round(p.position.y, 2)) for p in msg.poses]}) + "\n")
        people["frames"] += 1
        people["seen"] += [(round(p.position.x, 1), round(p.position.y, 1)) for p in msg.poses]

    nav.create_subscription(PoseArray, "/people", on_people, 10)
    # What the navigator asked for and what reached the base (they differ
    # when a collision monitor sits between them): (vx, wz).
    cmd = {"in": None, "out": None, "plan": None}
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Path

    # The brain's plan, 0.1 s a point: [[x, y]].
    nav.create_subscription(Path, "/plan", lambda m: cmd.__setitem__(
        "plan", [(round(q.pose.position.x, 2), round(q.pose.position.y, 2)) for q in m.poses]), 10)

    def on_cmd(key):
        return lambda m: cmd.__setitem__(key, (round(m.linear.x, 3), round(m.angular.z, 3)))

    nav.create_subscription(Twist, "/cmd_vel_smoothed", on_cmd("in"), 10)
    nav.create_subscription(Twist, "/cmd_vel", on_cmd("out"), 10)
    truth = {"people": []}  # where tb3_people.py's people are, if it runs
    nav.create_subscription(
        PoseArray, "/people_truth", lambda m: truth.__setitem__("people", [(q.position.x, q.position.y) for q in m.poses]), 10
    )
    start_people = nav.create_publisher(Empty, "/people_start", 10)

    def pose(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def where():
        """Where the robot really is (Gazebo), scored by."""
        return None if real["pose"] is None else real["pose"][:2]

    def believed():
        """Where the robot believes it is (AMCL)."""
        try:
            t = tf.lookup_transform("map", "base_footprint", Time()).transform.translation
            return t.x, t.y
        except Exception:  # noqa: BLE001 (no TF yet)
            return None

    def where_yaw():
        try:
            tr = tf.lookup_transform("map", "base_footprint", Time()).transform
            q = tr.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return tr.translation.x, tr.translation.y, yaw
        except Exception:  # noqa: BLE001 (no TF yet)
            return None

    def sim_now():
        return nav.get_clock().now().nanoseconds * 1e-9

    if os.environ.get("TB3_NO_POSE"):  # nobody says where it is: the Rust node finds out (`locate`)
        nav._waitForNodeToActivate("space_time_brain")
    else:
        nav.setInitialPose(pose(*START, 0.0))
        nav.waitUntilNav2Active(navigator="bt_navigator" if mode == "nav2" else "space_time_brain", localizer="amcl")
    t0 = time.time()
    while time.time() - t0 < 5.0:
        rclpy.spin_once(nav, timeout_sec=0.05)
    rows = []
    start_people.publish(Empty())
    # (`people` below is the count of people seen, not the flag.)
    import tb3_scene

    goals = SLOT_GOALS if slots else PEOPLE_GOALS if with_people or corners else GOALS
    if tb3_scene.name() == "corridor":
        goals = tb3_scene.CORRIDOR_GOALS
    open(out + ".going", "w").close()  # from here on, not getting there is a result
    for gx, gy, gyaw in goals:
        near["m"], near["at"] = math.inf, None
        people["frames"], people["seen"] = 0, []
        t_start, last, length = sim_now(), where(), 0.0
        trace = []
        person = {"m": math.inf, "contact_s": 0.0, "t": None}
        real["tilt"] = 0.0
        nav.goToPose(pose(gx, gy, gyaw))
        w0 = time.time()
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.05)
            p = where()
            if p is not None and last is not None:
                length += math.hypot(p[0] - last[0], p[1] - last[1])
            last = p if p is not None else last
            if p is not None:
                trace.append(p)
                if way:
                    way.write(json.dumps([round(time.time(), 2), len(rows), *(round(q, 3) for q in real["pose"])]) + "\n")
                if truth["people"]:
                    d = min(math.hypot(p[0] - x, p[1] - y) for x, y in truth["people"])
                    person["m"] = min(person["m"], d)
                    now = sim_now()
                    if d < CONTACT_M and person["t"] is not None:
                        person["contact_s"] += now - person["t"]
                    person["t"] = now
            if time.time() - w0 > 240.0:
                nav.cancelTask()
        result = nav.getResult()
        p = where() or (math.nan, math.nan)
        b = believed() or (math.nan, math.nan)
        row = {
            "mode": mode, "goal": [gx, gy, gyaw], "result": str(result).split(".")[-1],
            "time_s": round(sim_now() - t_start, 2), "length_m": round(length, 2),
            "off_m": round(math.hypot(p[0] - gx, p[1] - gy), 3),
            "believed_off_m": round(math.hypot(b[0] - gx, b[1] - gy), 3), "nearest_m": round(near["m"], 3),
            "nearest_at": near.get("at"),
            "wall_m": round(wall_distance(trace), 3),
            "person_m": round(person["m"], 3) if truth["people"] else None,
            "contact_s": round(person["contact_s"], 2) if truth["people"] else None,
            "wall_s": round(time.time() - w0, 1),
            "tilt_deg": round(real["tilt"], 1),
        }
        if mode != "nav2":
            # Where the brain saw "people" (there are none): the 5 commonest 0.1 m cells.
            counts = {}
            for c in people["seen"]:
                counts[c] = counts.get(c, 0) + 1
            row["tracks_a_frame"] = round(len(people["seen"]) / max(people["frames"], 1), 2)
            row["track_cells"] = sorted(counts.items(), key=lambda kv: -kv[1])[:5]
        rows.append(row)
        print(json.dumps(row), flush=True)
        with open(out, "a") as f:
            f.write(json.dumps(row) + "\n")
    if way:
        way.close()
    nav.destroy_node()
    rclpy.shutdown()
    bridge.send_signal(signal.SIGINT)
    bridge.wait(10)


def run(mode, out, brain, brain_args=None, launch_args=None, people=False, corners=False, give_way_m=0.0):
    import tb3_scene

    if mode == "nav2":
        import tb3_robot

        # The same robot as tb3_brain.launch.py's: IMU joined, Gazebo's pose of it.
        cmd = ROS2 + ["launch", "nav2_bringup", "tb3_simulation_launch.py", "headless:=True", "use_rviz:=False",
                      f"robot_sdf:={tb3_robot.robot_sdf()}", f"map:={tb3_scene.map_yaml()}"] + (launch_args or [])  # params_file:=..., say
    else:
        cmd = ROS2 + ["launch", os.path.join(HERE, "tb3_brain.launch.py"), f"brain:={brain}"]
        if brain_args:
            cmd.append(f"brain_args:={brain_args}")
        cmd += launch_args or []
    # A run left over from before (a killed run, say) would share the
    # simulation: its people and Gazebo would move this run's too.
    left = subprocess.run(["pgrep", "-f", "tb3_people.py|gz sim -r -s|tb3_compare.py _drive"],
                          capture_output=True, text=True).stdout.split()
    if left:
        print(f"processes of an earlier run are still running ({' '.join(left)}): stop them first", flush=True)
        return 2
    # A SIGTERM (`timeout`, say) stops this run as Ctrl-C does, so that its
    # processes are stopped below rather than left running.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    # Gazebo's bridge dies at start now and then (and then nothing moves):
    # a run that has sent no goal in its first 4 minutes starts over, up to 3
    # times. (Until 2026-12-23 one with no goal *done* did, which hid a robot
    # that drove and never got to its first goal.)
    for attempt in range(3):
        log = open(out + ".log", "w")
        sim = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        open(out, "w").close()
        if os.path.exists(out + ".going"):
            os.remove(out + ".going")
        crowd = None
        if people:
            time.sleep(15.0)  # Gazebo up first: they are spawned into it
            crowd = subprocess.Popen([sys.executable, os.path.join(HERE, "tb3_people.py"), "--ros-args", "-p", "use_sim_time:=true",
                                      "-p", f"give_way_m:={give_way_m}"],
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        child = subprocess.Popen([sys.executable, __file__, "_drive", mode, out] + (["--people"] if people else []) + (["--corners"] if corners else [])
                                 + [a for a in sys.argv if a == "--slots"],
                                 start_new_session=True)
        t0 = time.time()
        try:
            while child.poll() is None:
                time.sleep(2.0)
                if (time.time() - t0 > 240.0 and not os.path.exists(out + ".going")) or time.time() - t0 > 1800.0:
                    break
            if child.poll() is not None:
                return child.returncode
            print(f"no goal sent in time (attempt {attempt + 1}): starting over", flush=True)
        finally:
            for proc in (child, crowd, sim):
                if proc is None:
                    continue
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(20)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
            # Gazebo outlives a launch's SIGINT at times: anything left of this run.
            subprocess.run(["pkill", "-f", "gz sim -r -s /tmp/nav2_"], check=False)
    return 1


def report(specs):
    """Per goal, then each run's totals; NAME=A.jsonl,B.jsonl,... are runs
    of one setting, summed up as their mean and range."""
    print(f"{'':16}{'goal':>16}  {'result':>9}  {'time s':>7}  {'path m':>7}  {'off m':>6}  {'laser m':>7}  {'wall m':>6}")
    for spec in specs:
        name, paths = spec.split("=", 1)
        totals = []
        for k, path in enumerate(paths.split(",")):
            rows = [json.loads(line) for line in open(path) if line.strip()]
            if not rows:
                continue
            for r in rows if k == 0 else []:
                g = f"({r['goal'][0]:+.2f},{r['goal'][1]:+.2f})"
                print(f"{name:16}{g:>16}  {r['result']:>9}  {r['time_s']:7.1f}  {r['length_m']:7.2f}  {r['off_m']:6.2f}"
                      f"  {r['nearest_m']:7.2f}  {r.get('wall_m', math.nan):6.2f}")
            ok = sum(r["result"] == "SUCCEEDED" for r in rows)
            t = (ok, len(rows), sum(r["time_s"] for r in rows), sum(r["length_m"] for r in rows),
                 min(r["nearest_m"] for r in rows), min(r.get("wall_m", math.nan) for r in rows))
            totals.append(t)
            crowd = ""
            if rows[0].get("person_m") is not None:
                touched = sum((r["contact_s"] or 0.0) > 0.0 for r in rows)
                crowd = (f"  person {min(r['person_m'] for r in rows):.2f} m, touching in {touched} legs"
                         f" ({sum(r['contact_s'] for r in rows):.1f} s)")
            print(f"{name:16}{'run ' + str(k + 1):>16}  {f'{t[0]}/{t[1]}':>9}  {t[2]:7.1f}  {t[3]:7.2f}  {'':6}  {t[4]:7.2f}  {t[5]:6.2f}{crowd}")
        if len(totals) > 1:
            def span(i):
                v = [t[i] for t in totals]
                return f"{sum(v) / len(v):.2f} ({min(v):.2f}-{max(v):.2f})"
            print(f"{name:16}{'mean (range)':>16}  {sum(t[0] for t in totals)}/{sum(t[1] for t in totals)}"
                  f"  time {span(2)}  path {span(3)}  laser {span(4)}  wall {span(5)}")


def main():
    args = sys.argv[1:]
    if "--corridor" in args:
        # tb3_scene.py's corridor, for everything started from here on.
        os.environ["TB3_SCENE"] = "corridor"
    if args[0] == "_drive":
        drive(args[1], args[2], "--people" in args, "--corners" in args, "--slots" in args)
    elif args[0] == "report":
        report(args[1:])
    else:
        brain = args[args.index("--brain") + 1] if "--brain" in args else "target/release/examples/nav_brain"
        brain_args = args[args.index("--brain-args") + 1] if "--brain-args" in args else None
        launch_args = [a for a in args[2:] if ":=" in a]  # e.g. lookahead_s:=0.2
        give_way = float(args[args.index("--give-way") + 1]) if "--give-way" in args else 0.0
        sys.exit(run(args[0], args[1], os.path.abspath(brain), brain_args, launch_args, "--people" in args, "--corners" in args,
                     give_way))


if __name__ == "__main__":
    main()
