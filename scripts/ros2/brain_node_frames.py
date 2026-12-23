#!/usr/bin/env python3
"""What the Rust node (`ros2/brain_node`) and `brain_node.py` send the brain
from the same ROS 2 messages: both run at once on made-up ones (a turning,
moving robot; a laser or a point cloud; a map, a keep-out and a speed mask;
a goal), recording with BRAIN_FRAMES, and the two recordings are compared (but for
the velocity: a node that gets to a scan late uses a later odometry). Now
and then `brain_node.py` places a scan by an older transform than the scan's
own (1 frame in 149 when seen), which the Rust node waits for: x, y and yaw
then differ, and this fails.

    python3.12 scripts/ros2/brain_node_frames.py NODE NAV_BRAIN [points]

NODE is `ros2/brain_node/target/release/brain_node`.
"""

import json
import math
import os
import random
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

HERE = os.path.dirname(os.path.abspath(__file__))
FRAMES = 150
rng = random.Random(3)


def tf(parent, child, stamp, x, y, z, roll, yaw):
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id, m.header.stamp = parent, child, stamp
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = float(x), float(y), float(z)
    (sr, cr), (sy, cy) = [(math.sin(a / 2), math.cos(a / 2)) for a in (roll, yaw)]
    q = m.transform.rotation
    q.x, q.y, q.z, q.w = sr * cy, sr * sy, cr * sy, cr * cy
    return m


def grid(value):
    """A 12 m x 10 m map of `value(x, y)`."""
    m = OccupancyGrid()
    m.header.frame_id = "map"
    m.info.width, m.info.height, m.info.resolution = 240, 200, 0.05
    m.info.origin.position.x, m.info.origin.position.y = -1.0, -2.0
    m.data = [value(-1.0 + (i + 0.5) * 0.05, -2.0 + (j + 0.5) * 0.05) for j in range(200) for i in range(240)]
    return m


def main():
    node_exe, brain, points = sys.argv[1], sys.argv[2], "points" in sys.argv[3:]
    rclpy.init()
    node = rclpy.create_node("frames")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = {
        "map": node.create_publisher(OccupancyGrid, "/map", latched),
        "clock": node.create_publisher(Clock, "/clock", 1),
        "tf": node.create_publisher(TFMessage, "/tf", 100),
        "static": node.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        "odom": node.create_publisher(Odometry, "/odom", 10),
        "goal": node.create_publisher(PoseStamped, "/goal_pose", 10),
        "amcl": node.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", 10),
        "scan": node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data),
        "cloud": node.create_publisher(PointCloud2, "/cloud", qos_profile_sensor_data),
    }  # fmt: skip
    infos = []
    for k, (kind, base, mult, value) in enumerate([
        (0, 0.0, 1.0, lambda x, y: 100 if 3 < x < 4 and 3 < y < 5 else 0),
        (1, 100.0, -1.0, lambda x, y: 60 if 1.0 < x < 2.0 else 0),
    ]):  # fmt: skip
        info, mask = [node.create_publisher(t, f"/{n}{k}", latched) for t, n in ((CostmapFilterInfo, "info"), (OccupancyGrid, "mask"))]
        infos.append((info, mask))
        mask.publish(grid(value))
        info.publish(CostmapFilterInfo(type=kind, filter_mask_topic=f"/mask{k}", base=base, multiplier=mult))
    pub["map"].publish(grid(lambda x, y: -1 if x > 10.5 else 100 if abs(x + 0.9) < 0.1 or abs(y - 7.5) < 0.1 or math.hypot(x - 6, y) < 0.4 else 0))
    pub["static"].publish(TFMessage(transforms=[tf("base_link", "laser", Clock().clock, 0.2, 0.05, 0.3, 0.1 if points else 0.0, 0.7)]))

    folder = tempfile.mkdtemp()
    outs = {name: os.path.join(folder, name) for name in ("rust", "python")}
    args = ["-p", "use_sim_time:=true", "-p", f"brain:={brain}", "-p", "brain_args:=--radius 0.25 --plan-budget-ms 40", "-p", "cloud:=/cloud",
            "-p", f"points:={str(points).lower()}", "-p", "filter_info_topics:=/info0,/info1", "-p", "localisation_padding:=1.0",
            "-p", "footprint:='[[0.3, 0.2], [-0.3, 0.2], [-0.3, -0.2], [0.3, -0.2]]'"]  # fmt: skip
    nodes = [
        subprocess.Popen(cmd + ["--ros-args", "-r", f"__node:={name}", "-r", f"/cmd_vel:=/{name}/cmd_vel", *args],
                         env=dict(os.environ, BRAIN_FRAMES=outs[name]))
        for name, cmd in (("rust", [node_exe]), ("python", [sys.executable, os.path.join(HERE, "brain_node.py")]))
    ]  # fmt: skip
    clock = Clock()
    try:
        while all(p.poll() is None for p in nodes) and pub["scan"].get_subscription_count() + pub["cloud"].get_subscription_count() < 2:
            time.sleep(0.1)
        time.sleep(2.0)
        for k in range(FRAMES * 2):  # 20 Hz: the odometry; every other time a scan, stamped in between
            t = 5.0 + k * 0.05
            clock.clock.sec, clock.clock.nanosec = int(t), int(round((t % 1) * 1e9))
            now = clock.clock
            a = t * 0.4
            x, y = 1.5 + 1.2 * math.sin(a), 1.0 + math.cos(0.7 * a)
            pub["tf"].publish(TFMessage(transforms=[tf("map", "odom", now, 0.3, -0.1, 0.0, 0.0, 0.2 + 0.01 * a),
                                                    tf("odom", "base_link", now, x, y, 0.0, 0.0, 6.0 * math.sin(a))]))  # fmt: skip
            time.sleep(0.02)  # each topic's message there before the next one's
            o = Odometry()
            o.header.stamp = now
            o.twist.twist.linear.x, o.twist.twist.linear.y = 0.4 * math.cos(a), 0.1
            if k % 100 < 60:  # else: from how the pose moves
                pub["odom"].publish(o)
            if k % 50 == 10:
                p = PoseWithCovarianceStamped()
                p.pose.covariance[0], p.pose.covariance[1], p.pose.covariance[7] = 0.001 * (k // 50), 0.0004, 0.002
                pub["amcl"].publish(p)
            if k % 100 == 20:
                g = PoseStamped()
                g.header.frame_id = ["map", "odom"][k // 100 % 2]
                g.pose.position.x, g.pose.position.y, g.pose.orientation.w = 5.0 - k / 100, 5.5, 1.0
                pub["goal"].publish(g)
            time.sleep(0.02)
            pub["clock"].publish(clock)
            time.sleep(0.02)
            if k % 2:
                taken = Clock().clock
                back = t - 0.03
                taken.sec, taken.nanosec = int(back), int(round((back % 1) * 1e9))
                if points:
                    c = PointCloud2(height=1, width=3000, point_step=16, row_step=48000, is_dense=True)
                    c.header.frame_id, c.header.stamp = "laser", taken
                    c.fields = [PointField(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate("xyz")]
                    pts = np.random.default_rng(k).normal([2, 0, 0, 0], [2, 2, 0.5, 1], (3000, 4)).astype(np.float32)
                    pts[::97, 1] = np.nan
                    c.data = pts.tobytes()
                    pub["cloud"].publish(c)
                else:
                    s = LaserScan(angle_min=-3.0, angle_increment=0.0175, range_max=12.0, range_min=0.1)
                    s.header.frame_id, s.header.stamp = "laser", taken
                    s.ranges = [math.inf if rng.random() < 0.1 else rng.uniform(0.5, 9.0) for _ in range(343)]
                    pub["scan"].publish(s)
                time.sleep(0.06)
    finally:
        for p in nodes:
            p.terminate()
            p.wait()
    sent = {name: [json.loads(line) for line in open(path)] for name, path in outs.items()}
    sys.exit(compare(sent["rust"], sent["python"]))


def near(a, b, tol=1e-6):
    """Whether two JSON values are the same, numbers to within `tol`."""
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(near(a[k], b[k], tol) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(near(x, y, tol) for x, y in zip(a, b))
    if isinstance(a, bool) or not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
        return a == b
    return abs(a - b) <= tol


def compare(rust, python):
    def frames(sent):
        out = {}
        for m in sent:
            if "t" in m:
                m["points"] = sorted(m.get("points", []))
                out[round(m["t"], 3)] = m
        return out

    a, b = frames(rust), frames(python)
    both = sorted(a.keys() & b.keys())
    keys = sorted({k for t in both for k in (*a[t], *b[t])})
    wrong = {k: [t for t in both if not near(a[t].get(k), b[t].get(k), 0.0011 if k == "points" else 1e-6)] for k in keys}
    print(f"frames: {len(a)} and {len(b)} sent, {len(both)} by both")
    for k in keys:
        print(f"  {k:16} the same in {len(both) - len(wrong[k])}", *(f"(at {t}: {str(a[t].get(k))[:60]} / {str(b[t].get(k))[:60]})" for t in wrong[k][:2]))
    # The velocity is the last odometry's: which one that is depends on when a node gets to the scan.
    bad = sum(len(w) for k, w in wrong.items() if k not in ("vx", "vy"))
    for what in ("map", "goal", "footprint"):
        ra, rb = [[m[what] for m in s if what in m] for s in (rust, python)]
        ok = near(ra[-1:], rb[-1:]) if what == "map" else near(ra, rb)
        bad += not ok
        print(f"  {what}: {len(ra)} and {len(rb)} sent, {'the same' if ok else 'DIFFERENT'}")
        if not ok and what != "map":
            print("   ", ra, "\n   ", rb)
    return bad > 0


if __name__ == "__main__":
    main()
