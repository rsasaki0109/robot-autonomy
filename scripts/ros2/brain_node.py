#!/usr/bin/env python3
"""A ROS 2 node that drives a robot with the space-time brain
(`examples/nav_brain.rs`) in place of Nav2.

It speaks Nav2's interface, so what drives Nav2 can drive it: the
`navigate_to_pose` and `navigate_through_poses` actions (and `/goal_pose`),
with Nav2's feedback and error codes, goals in any TF frame and their
final heading; and it is a lifecycle node, which Nav2's
`lifecycle_manager` can start and stop (`autostart:=false`, and
`bond_timeout: 0.0` for the manager), as `nav2_simple_commander` and
Nav2's `waypoint_follower` expect. In: `/map` (OccupancyGrid), `/scan`
(LaserScan), `/odom` (for the velocity; without it, from how the TF pose
moves) and TF `map` -> `base_link` (for the pose, at the time each scan
was taken: a scan that arrives late is still placed where it was seen).
Out: `cmd_vel_topic` (Twist, or TwistStamped with `stamped_cmd_vel`; e.g.
`cmd_vel_nav` with Nav2's collision_monitor in between, as in Nav2's own
bringup), `/plan` (Path, the next 3 s) and `/people`
(PoseArray in `map_frame`: the people the brain tracks, each facing the way
it walks).

Every scan (at most 10 a second) goes to the brain, which tracks the people
in it; or, with `points:=true`, every point cloud on `cloud` (a 3D
lidar's), moved into `base_frame`, cut to `cloud_min_z`..`cloud_max_z` (m)
and thinned to `cloud_cell` (m), as points: the brain then finds people as
clusters of points standing up (see `nav_brain`'s "points"); every
`replan_s` the brain also plans, in space and time, around
where those people will be. Between plans the node follows the plan: the
plan's velocity plus `kp` times how far the robot is off it, as a
differential drive (turn toward that velocity, go as much of it as the
heading allows) or, with `holonomic:=true` (a legged robot such as the
Go2), straight in the body frame.

    cargo build --release --example nav_brain --features navigation,perception
    python3 scripts/ros2/brain_node.py --ros-args -p use_sim_time:=true \\
        -p brain:=target/release/examples/nav_brain -p brain_args:="--limits 1,0,0,1.5"

Nav2's actions: `navigate_to_pose` and `navigate_through_poses` (the
brain plans and follows), `compute_path_to_pose` (the brain's path, around
where people will be, without changing what the robot does),
`follow_path` (follows the given path at up to `max_speed`, no planning
meanwhile; FAILED_TO_MAKE_PROGRESS after 10 s without 0.1 m), and the
behaviours `spin`, `backup` and `drive_on_heading` (open loop on the
pose: no collision check of their own, so put Nav2's collision_monitor in
front of the robot; TIMEOUT past `time_allowance`, none if it is 0). A new
goal of any kind ends the one under way.

Parameters: `brain`, `brain_args`, `replan_s` (0.4), `kp` (1.0),
`tight_follow` (false; with a footprint, on a body that cannot step
sideways: follow the plan's path rather than its clock, a carrot 0.2 m
along it, turning on the spot while the heading is off by more than 20
degrees, as the planner checks the outline turning, and forward or back
as the plan faces; in the last 0.15 m, holding the goal's heading and
closing the gap along the body), `relocalise` (false: when the scan stops fitting the map, as after a
shove the odometry did not feel, find the pose nearby that fits and hand
it to AMCL as `/initialpose`; `relocalise.py`), `scan_match` (false: 5
times a second, the pose within 0.25 m and 0.15 rad of AMCL's where the
scan fits the map best; where 75 % or more of it fits, the brain plans
and follows from that pose instead of AMCL's, until 2 s pass with no
such fit; AMCL is left as it is), `slip_check` (false: when
the odometry says the robot went 0.1 m in half a second and the scan has
barely changed (under 15 % of its beams by 3 cm or more), the wheels are
slipping, as when someone holds the robot: stand for a second rather
than push on), `verify_goal` (false: at the goal, stand and check the
scan fits the map there before saying SUCCEEDED; if under 60 % of it
does, look for the pose within a metre it fits (75 % or more), hand that
to AMCL and go on to the goal, or else abort: lost, or knocked over),
`holonomic` (false), `max_speed` (1.0), `max_turn` (1.5), `goal_tolerance`
(0.25), `pre_turn` (true: a differential drive that waits turns to face
where the plan goes next), `lookahead_s` (0.5: a differential drive steers
for where the plan will be this much later), `reverse` (false: a
differential drive that may back up goes backward where the plan goes
behind it, and waiting lines up with where the plan goes next, either
way, instead of turning round on the spot), `foresee` (false: a round
differential drive takes, of 405 commands played forward 1.6 s as fast as
it speeds up (`accel`, 1.0 m/s²) and starts to turn (`turn_accel`, 2.0
rad/s²), the one that stays nearest the plan and off people and walls,
`foresee.py`; `lookahead_s` and `pre_turn` then count for nothing),
`map_frame` (map), `base_frame`
(base_link), `odom_frame` (odom),
`points` (false: use /scan), `cloud` (utlidar/cloud), `cloud_min_z` /
`cloud_max_z` (-0.2 / 1.4), `cloud_cell` (0.05), `autostart` (true:
configure and activate itself), `yaw_goal_tolerance` (0.25 rad; at the goal
the robot turns to the goal's heading; `use_goal_yaw` false to skip that),
`through_tolerance` (0.5 m: how near `navigate_through_poses` passes the
poses before the last), `failure_tolerance` (5 s: a goal aborts when every
plan for this long has failed, with ComputePathToPose's error code:
205 start occupied, 206 goal occupied, 208 no valid path),
`cmd_vel_topic` (/cmd_vel), `stamped_cmd_vel` (false),
`filter_info_topics` ("": comma-separated CostmapFilterInfo topics, as
Nav2's `costmap_filter_info_server` publishes them; a keep-out mask's
lethal cells (100) are walls to the brain, and a speed mask
(percent or absolute) caps the speed, of the plan and of following it,
where the robot is, as Nav2's speed filter does: 0 or unknown is no
limit, otherwise `base + multiplier * value`), `footprint` ("": Nav2's
costmap `footprint`, "[[x, y], ...]" in `base_frame`; the brain checks the
outline at each move's heading, not a circle of its `--radius`),
`footprint_padding` (0.01 m, as Nav2: each point moved this much
outward along x and y). As Nav2's costmaps, the node takes a new outline
on `footprint` (geometry_msgs/Polygon, an empty one: back to round) while
it runs, as a robot that picks something up or opens a flap would send,
and publishes the outline it plans with, where the robot is, on
`published_footprint` (PolygonStamped in `map_frame`; 16 points round
`--radius` without one) for Nav2's collision_monitor and RViz. With a
footprint and `outline_guard` (false: on TB3 it did not help, see
`results/footprint.txt`), every command following the plan is first
played forward
`outline_horizon_s` (0.6 s): where that would bring the outline nearer
the map's walls than `outline_margin` (0.05 m; or, inside that, nearer
than it already is), the node halves the speed, or only turns; if neither
helps, it takes the small move or turn (0.1 m/s, 0.5 rad/s) that takes
the outline furthest from the walls, or stands if none takes it further.
With a footprint and `localisation_padding` k (0: off), the outline the
brain plans with is padded by a further k times AMCL's standard deviation
of position (the larger axis of `amcl_pose`'s covariance; to the
centimetre, at most `max_localisation_padding`, 0.1 m), so the plan
leaves more room where the robot is less sure where it is.
"""

import collections
import json
import math
import os
import shlex
import subprocess
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import (
    Point32,
    Polygon,
    PolygonStamped,
    Pose,
    PoseArray,
    PoseStamped,
    PoseWithCovarianceStamped,
    Twist,
    TwistStamped,
)
from nav2_msgs.action import (
    BackUp,
    ComputePathToPose,
    DriveOnHeading,
    FollowPath,
    NavigateThroughPoses,
    NavigateToPose,
    Spin,
)
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

from foresee import Walls, foresee
from relocalise import Relocaliser, scan_points


# How long a scan waits for the transform of its time, at most (s).
TF_WAIT_S = 0.1


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def duration(s):
    d = Duration()
    ns = max(int(s * 1e9), 0)
    d.sec, d.nanosec = divmod(ns, 1_000_000_000)
    return d


def pose2d(tf):
    """A TransformStamped as (x, y, yaw)."""
    t = tf.transform.translation
    return t.x, t.y, yaw_of(tf.transform.rotation)


def compose(a, b):
    """The 2D transform `a` then `b` (each (x, y, yaw)): `a` applied to `b`."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def carried(pose, then, now):
    """`pose` moved on as the robot moved from `then` to `now` (both in
    another frame, as the odometry sees it)."""
    c, s = math.cos(then[2]), math.sin(then[2])
    dx, dy = now[0] - then[0], now[1] - then[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy  # the move in the robot's own frame
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly, wrap(pose[2] + now[2] - then[2])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


KEEPOUT, SPEED_PERCENT, SPEED_ABSOLUTE = 0, 1, 2  # CostmapFilterInfo types


def mask_at(mask, x, y):
    """The mask's value at (x, y), -1 off it."""
    info = mask.info
    i = math.floor((x - info.origin.position.x) / info.resolution)
    j = math.floor((y - info.origin.position.y) / info.resolution)
    if 0 <= i < info.width and 0 <= j < info.height:
        return mask.data[j * info.width + i]
    return -1


# Why a plan failed (nav_brain's plan_error) as ComputePathToPose's codes.
E = ComputePathToPose.Result
PLAN_ERRORS = (("start is blocked", E.START_OCCUPIED), ("goal is blocked", E.GOAL_OCCUPIED))


def padded(outline, padding):
    """A footprint with each point moved `padding` outward along x and y,
    as Nav2's `padFootprint`."""
    pad = lambda v: v + math.copysign(padding, v) if v != 0 else v
    return [[pad(float(x)), pad(float(y))] for x, y in outline]


def rollout(pose, cmd, horizon_s, step_s=0.1):
    """The poses a body-frame command (vx, vy, wz) reaches every `step_s`
    over `horizon_s` from `pose` (x, y, yaw)."""
    x, y, yaw = pose
    vx, vy, wz = cmd
    out = []
    for _ in range(max(1, round(horizon_s / step_s))):
        c, s = math.cos(yaw), math.sin(yaw)
        x += (c * vx - s * vy) * step_s
        y += (s * vx + c * vy) * step_s
        yaw += wz * step_s
        out.append((x, y, yaw))
    return out


def outline_gap(outline, walls, res, poses):
    """The least distance (m) from `outline` at any of `poses` to a wall
    cell's box (its centre, less half a cell); 0 or less where it covers
    one, -half a cell with a centre inside it."""
    poly = np.asarray(outline, float)
    a, b = poly, np.roll(poly, -1, 0)
    ab = b - a
    reach = np.hypot(poly[:, 0], poly[:, 1]).max() + 0.5
    gap = math.inf
    for x, y, yaw in poses:
        near = walls[np.abs(walls[:, 0] - x) + np.abs(walls[:, 1] - y) < reach * 1.5]
        if len(near) == 0:
            continue
        c, s = math.cos(yaw), math.sin(yaw)
        d = near - [x, y]
        p = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)
        t = np.clip(((p[:, None] - a) * ab).sum(-1) / (ab * ab).sum(-1), 0.0, 1.0)
        dist = np.hypot(*(p[:, None] - (a + t[..., None] * ab)).transpose(2, 0, 1)).min(1)
        px, py = p[:, 0:1], p[:, 1:2]
        cross = ((a[:, 1] > py) != (b[:, 1] > py)) & (
            px < (b[:, 0] - a[:, 0]) * (py - a[:, 1]) / (b[:, 1] - a[:, 1] + 1e-12) + a[:, 0]
        )
        inside = cross.sum(1) % 2 == 1
        gap = min(gap, float(np.where(inside, -dist, dist).min()) - res / 2)
    return gap


def brain_flag(args, name, default):
    """A number flag's value in the brain's arguments, or `default`."""
    words = shlex.split(args)
    return float(words[words.index(name) + 1]) if name in words[:-1] else default


def turned(q):
    """A quaternion's rotation matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class Brain(LifecycleNode):
    def __init__(self):
        super().__init__("space_time_brain")
        p = self.declare_parameter
        self.brain_path = p("brain", "target/release/examples/nav_brain").value
        self.brain_args = p("brain_args", "").value
        self.replan_s = p("replan_s", 0.4).value
        self.kp = p("kp", 1.0).value
        self.holonomic = p("holonomic", False).value
        self.max_speed = p("max_speed", 1.0).value
        self.max_turn = p("max_turn", 1.5).value
        self.goal_tol = p("goal_tolerance", 0.25).value
        self.pre_turn = p("pre_turn", True).value
        self.lookahead_s = p("lookahead_s", 0.5).value
        self.tight_follow = p("tight_follow", False).value
        self.reverse = p("reverse", False).value
        self.backing = False  # going backward (with `reverse`)
        self.foresee = p("foresee", False).value
        self.accel, self.turn_accel = p("accel", 1.0).value, p("turn_accel", 2.0).value
        self.people = (0.0, [])  # when seen, [x, y, vx, vy]: for `foresee`
        self.wall_cells = (None, None)  # (map message, its Walls)
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.odom_frame = p("odom_frame", "odom").value
        cloud = p("cloud", "utlidar/cloud").value
        self.cloud_topic = cloud if p("points", False).value else ""
        self.cloud_z = (p("cloud_min_z", -0.2).value, p("cloud_max_z", 1.4).value)
        self.cloud_cell = p("cloud_cell", 0.05).value
        self.use_goal_yaw = p("use_goal_yaw", True).value
        self.yaw_tol = p("yaw_goal_tolerance", 0.25).value
        self.through_tol = p("through_tolerance", 0.5).value
        self.failure_tol = p("failure_tolerance", 5.0).value
        self.stamped = p("stamped_cmd_vel", False).value
        cmd_topic = p("cmd_vel_topic", "/cmd_vel").value
        autostart = p("autostart", True).value
        filter_topics = [t.strip() for t in p("filter_info_topics", "").value.split(",") if t.strip()]
        self.relocalise = p("relocalise", False).value
        self.scan_match = p("scan_match", False).value
        self.correction, self.corrected_at = None, -math.inf  # (x, y, yaw) on AMCL's pose
        self.slip_check = p("slip_check", False).value
        self.verify_goal = p("verify_goal", False).value
        self.padding = p("footprint_padding", 0.01).value
        outline = p("footprint", "").value.strip()
        self.footprint = padded(json.loads(outline), self.padding) if outline else None
        self.sent_footprint = None
        self.loc_k = p("localisation_padding", 0.0).value
        self.loc_max = p("max_localisation_padding", 0.1).value
        self.loc_sigma = 0.0
        self.outline_guard = p("outline_guard", False).value
        self.outline_margin = p("outline_margin", 0.05).value
        self.outline_horizon = p("outline_horizon_s", 0.6).value
        self.walls = (None, None)  # (map message, its wall cells' centres)
        self.outline_stops = [0, 0, 0, 0]  # commands: halved, turn only, stopped, of all
        radius = brain_flag(self.brain_args, "--radius", 0.35)
        self.radius = radius
        self.round = [
            [radius * math.cos(i * math.pi / 8), radius * math.sin(i * math.pi / 8)] for i in range(16)
        ]
        self.odom_hist = collections.deque(maxlen=200)  # (t, x, y) of /odom
        self.scan_hist = collections.deque(maxlen=40)  # (t, ranges)
        self.slip_until = -math.inf
        self.slips = 0
        self.filters = {}  # mask topic -> [type, base, multiplier, OccupancyGrid or None]

        self.proc = None
        self.stop = threading.Event()
        self.active = False
        self.task = 0  # bumped by every new goal; a running one sees it and ends
        self.goal_yaw = None
        self.goal_set_at = 0.0
        self.plan_ok_at = 0.0  # when the brain last planned to the goal
        self.lock = threading.Lock()
        self.scan = None  # latest LaserScan
        self.twist = (0.0, 0.0)  # body-frame linear velocity from /odom
        self.turning = 0.0  # turn rate from /odom
        self.odom_at = None  # clock time (s) of the last /odom
        self.goal = None
        self.plan = []  # [[t, x, y]]
        self.facing = []  # with a footprint: the plan's heading at each point
        self.sent_goal = None
        self.map_msg = None
        self.map_sent = False
        self.lags = []
        self.unplaced = 0  # scans the latest transform had to place
        self.seen = []  # people tracked, per frame
        self.risky = []  # plans over the risk threshold, per plan
        self.last_plan_error = None  # why the last plan failed, if it did
        self.following = False  # following a given path (FollowPath), not planning
        self.behaviour = None  # (vx, vy, wz) a behaviour (Spin, BackUp...) commands
        self.path_requests = []  # ComputePathToPose requests for the brain

        group = ReentrantCallbackGroup()
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched, callback_group=group)
        # Best effort, as laser drivers and pointcloud_to_laserscan publish.
        if self.cloud_topic:
            self.create_subscription(
                PointCloud2, self.cloud_topic, self.on_scan, qos_profile_sensor_data, callback_group=group
            )
        else:
            self.create_subscription(
                LaserScan, "/scan", self.on_scan, qos_profile_sensor_data, callback_group=group
            )
        self.create_subscription(Odometry, "/odom", self.on_odom, 10, callback_group=group)
        self.group, self.latched = group, latched
        for topic in filter_topics:
            self.create_subscription(CostmapFilterInfo, topic, self.on_filter_info, latched, callback_group=group)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal_pose, 10, callback_group=group)
        self.cmd_pub = self.create_publisher(TwistStamped if self.stamped else Twist, cmd_topic, 10)
        self.path_pub = self.create_publisher(Path, "/plan", 10)
        self.people_pub = self.create_publisher(PoseArray, "/people", 10)
        self.create_subscription(Polygon, "footprint", self.on_footprint, 10, callback_group=group)
        if self.loc_k > 0.0:
            self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_amcl_pose, 10, callback_group=group)
        self.footprint_pub = self.create_publisher(PolygonStamped, "published_footprint", 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_timer(0.05, self.control, callback_group=group)
        if (self.relocalise or self.verify_goal or self.scan_match) and not self.cloud_topic:
            self.relocaliser = None  # built from the map
            self.relocalised_at = -math.inf
            self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
            self.relocalising = threading.Lock()  # one search at a time
        if self.relocalise and not self.cloud_topic:
            self.create_timer(0.25, self.check_localisation, callback_group=group)
        if self.scan_match and not self.cloud_topic:
            self.create_timer(0.2, self.match_scan, callback_group=group)
        for action, name, run in (
            (NavigateToPose, "navigate_to_pose", self.navigate),
            (NavigateThroughPoses, "navigate_through_poses", self.navigate_through),
            (ComputePathToPose, "compute_path_to_pose", self.compute_path),
            (FollowPath, "follow_path", self.follow_path),
            (Spin, "spin", self.spin),
            (BackUp, "backup", lambda h: self.drive_straight(h, BackUp, -1.0)),
            (DriveOnHeading, "drive_on_heading", lambda h: self.drive_straight(h, DriveOnHeading, 1.0)),
        ):
            ActionServer(
                self,
                action,
                name,
                execute_callback=run,
                goal_callback=self.on_goal_request,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=group,
            )
        if autostart:
            self.trigger_configure()
            self.trigger_activate()

    # --- lifecycle --------------------------------------------------------

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.proc = subprocess.Popen(
            [self.brain_path, *shlex.split(self.brain_args)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        with self.lock:
            self.map_sent = False
            self.sent_goal = None
        self.stop.clear()
        threading.Thread(target=self.think, args=(self.proc,), daemon=True).start()
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.active = True
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.active = False
        self.set_goal(None)
        self.publish_cmd(0.0, 0.0, 0.0)
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self.end_brain()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.active = False
        self.end_brain()
        return TransitionCallbackReturn.SUCCESS

    def end_brain(self):
        self.stop.set()
        if self.proc is not None:
            self.proc.terminate()
            self.proc = None

    def on_goal_request(self, _goal):
        return GoalResponse.ACCEPT if self.active else GoalResponse.REJECT

    # --- inputs ---------------------------------------------------------

    def on_map(self, msg):
        with self.lock:
            self.map_msg = msg
            self.map_sent = False

    def on_filter_info(self, info):
        topic = info.filter_mask_topic
        with self.lock:
            new = topic not in self.filters
            mask = None if new else self.filters[topic][3]
            self.filters[topic] = [info.type, info.base, info.multiplier, mask]
            if info.type == KEEPOUT:
                self.map_sent = False
        if new:
            self.get_logger().info(f"costmap filter (type {info.type}) on {topic}")
            self.create_subscription(
                OccupancyGrid, topic, lambda m, t=topic: self.on_mask(t, m), self.latched, callback_group=self.group
            )

    def on_mask(self, topic, msg):
        self.get_logger().info(f"filter mask {topic}: {msg.info.width} x {msg.info.height}")
        with self.lock:
            self.filters[topic][3] = msg
            if self.filters[topic][0] == KEEPOUT:
                self.map_sent = False

    def with_keepout(self, m):
        """The map's cells as runs of equal ones, [value, count], with the
        keep-out masks' lethal cells (100) as walls. Only what the brain
        tells apart is kept: wall (100), free (0) and unknown (-1). A list
        of a large map's cells took it hundreds of MB to read."""
        info = m.info
        data = np.array(m.data, dtype=np.int8).reshape(info.height, info.width)
        with self.lock:
            masks = [f[3] for f in self.filters.values() if f[0] == KEEPOUT and f[3] is not None]
        if masks:
            xs = info.origin.position.x + (np.arange(info.width) + 0.5) * info.resolution
            ys = info.origin.position.y + (np.arange(info.height) + 0.5) * info.resolution
            gx, gy = np.meshgrid(xs, ys)
            for mask in masks:
                mi = mask.info
                mdata = np.array(mask.data, dtype=np.int8).reshape(mi.height, mi.width)
                i = np.floor((gx - mi.origin.position.x) / mi.resolution).astype(int)
                j = np.floor((gy - mi.origin.position.y) / mi.resolution).astype(int)
                inside = (i >= 0) & (j >= 0) & (i < mi.width) & (j < mi.height)
                lethal = np.zeros_like(inside)
                lethal[inside] = mdata[j[inside], i[inside]] >= 100
                data[lethal] = 100
        cells = np.where(data >= 50, 100, np.where(data < 0, -1, 0)).astype(np.int8).ravel()
        starts = np.concatenate(([0], np.flatnonzero(np.diff(cells)) + 1))
        counts = np.diff(np.append(starts, cells.size))
        return [[int(v), int(n)] for v, n in zip(cells[starts], counts)]

    def speed_cap(self, x, y):
        """The lowest speed (m/s) the speed masks allow at (x, y), or None."""
        cap = None
        with self.lock:
            filters = list(self.filters.values())
        for kind, base, mult, mask in filters:
            if kind not in (SPEED_PERCENT, SPEED_ABSOLUTE) or mask is None:
                continue
            v = mask_at(mask, x, y)
            if v <= 0:
                continue
            limit = base + mult * v
            if kind == SPEED_PERCENT:
                if not 0.0 < limit < 100.0:
                    continue
                limit = self.max_speed * limit / 100.0
            cap = limit if cap is None else min(cap, limit)
        return cap

    def on_scan(self, msg):
        with self.lock:
            self.scan = msg
        if self.slip_check:
            self.check_slip(msg)

    def check_slip(self, msg):
        """With `slip_check`: wheels turning while the world stands still."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        r = np.asarray(msg.ranges, dtype=float)
        self.scan_hist.append((t, r))
        old = next((h for h in reversed(self.scan_hist) if t - h[0] >= 0.5), None)
        with self.lock:
            odom = list(self.odom_hist)
        if old is None or len(odom) < 2 or len(old[1]) != len(r):
            return
        def at(when):
            return min(odom, key=lambda o: abs(o[0] - when))
        a, b = at(old[0]), at(t)
        if abs(a[0] - old[0]) > 0.1 or abs(b[0] - t) > 0.1 or math.hypot(b[1] - a[1], b[2] - a[2]) < 0.1:
            return
        both = np.isfinite(r) & np.isfinite(old[1])
        if both.sum() < 30:
            return
        changed = float(np.mean(np.abs(r[both] - old[1][both]) >= 0.03))
        if changed < 0.15:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now >= self.slip_until:
                self.slips += 1
                self.get_logger().warn(
                    f"wheels slipping: odometry moved {math.hypot(b[1] - a[1], b[2] - a[2]):.2f} m in"
                    f" {t - old[0]:.1f} s, {changed:.0%} of the scan changed: standing a second"
                )
            self.slip_until = now + 1.0

    def points(self, cloud):
        """The cloud in `base_frame`, held level (a legged robot leans, on
        stairs for one), in the height band, one point per `cloud_cell` cell;
        and how the body leaned (rise a metre, ahead and to the left). None
        without its transform."""
        try:
            tf = self.tf.lookup_transform(self.base_frame, cloud.header.frame_id, Time())
        except Exception:  # noqa: BLE001 (no TF yet)
            return None
        level = np.eye(3)
        for at in (Time.from_msg(cloud.header.stamp), Time()):
            try:
                stands = self.tf.lookup_transform(self.map_frame, self.base_frame, at)
            except Exception:  # noqa: BLE001 (not yet, or no map)
                continue
            level = turned(stands.transform.rotation)
            yaw = math.atan2(level[1, 0], level[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            level = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ level
            break
        xyz = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        o = tf.transform.translation
        pts = xyz.astype(np.float64) @ turned(tf.transform.rotation).T + np.array([o.x, o.y, o.z])
        pts = pts @ level.T
        pts = pts[(pts[:, 2] >= self.cloud_z[0]) & (pts[:, 2] <= self.cloud_z[1])]
        _, keep = np.unique(np.floor(pts / self.cloud_cell).astype(np.int64), axis=0, return_index=True)
        lean = [round(float(-level[k, 2] / level[2, 2]), 4) for k in (0, 1)]
        return np.round(pts[np.sort(keep)], 3).tolist(), lean

    def on_odom(self, msg):
        with self.lock:
            self.twist = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)
            self.turning = msg.twist.twist.angular.z
            self.odom_at = self.get_clock().now().nanoseconds * 1e-9
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.odom_hist.append((stamp, msg.pose.pose.position.x, msg.pose.pose.position.y))

    def on_amcl_pose(self, msg):
        c = msg.pose.covariance
        sxx, sxy, syy = c[0], c[1], c[7]
        # The larger eigenvalue of the 2x2 position covariance.
        big = 0.5 * (sxx + syy) + math.sqrt(max(0.0, 0.25 * (sxx - syy) ** 2 + sxy * sxy))
        with self.lock:
            self.loc_sigma = math.sqrt(max(0.0, big))

    def on_footprint(self, msg):
        outline = [[p.x, p.y] for p in msg.points]
        with self.lock:
            self.footprint = padded(outline, self.padding) if len(outline) >= 3 else None

    def on_goal_pose(self, msg):
        if not self.active:
            return
        goal = self.in_map(msg)
        if goal is not None:
            self.set_goal(goal[:2], goal[2])

    def in_map(self, msg):
        """A PoseStamped as (x, y, yaw) in `map_frame`; None without the
        transform."""
        x, y = msg.pose.position.x, msg.pose.position.y
        yaw = yaw_of(msg.pose.orientation)
        frame = msg.header.frame_id or self.map_frame
        if frame == self.map_frame:
            return x, y, yaw
        try:
            tf = self.tf.lookup_transform(self.map_frame, frame, Time())
        except Exception:  # noqa: BLE001 (no such frame, or not yet)
            return None
        o = tf.transform.translation
        th = yaw_of(tf.transform.rotation)
        c, s = math.cos(th), math.sin(th)
        return o.x + c * x - s * y, o.y + s * x + c * y, wrap(yaw + th)

    def set_goal(self, goal, yaw=None):
        """A new goal (or None to stop): any task under way ends."""
        now = self.get_clock().now().nanoseconds * 1e-9
        with self.lock:
            self.goal = goal
            self.goal_yaw = yaw if self.use_goal_yaw else None
            self.plan = []
            self.task += 1
            self.goal_set_at = self.plan_ok_at = now
            self.last_plan_error = None
            self.following = False
            self.behaviour = None
            return self.task

    def pose(self, stamp=None, raw=False):
        """The robot in `map_frame`: at `stamp` (where the scan was taken)
        if the TF has it, else the latest; with `scan_match`, corrected by
        the last fit of the scan to the map (unless `raw`)."""
        tf = None
        if stamp is not None:
            try:
                tf = self.tf.lookup_transform(self.map_frame, self.base_frame, Time.from_msg(stamp))
            except Exception:  # noqa: BLE001 (not in the buffer: the latest instead)
                pass
        if tf is None:
            try:
                tf = self.tf.lookup_transform(self.map_frame, self.base_frame, Time())
            except Exception:  # noqa: BLE001 (no TF yet)
                return None
        yaw = yaw_of(tf.transform.rotation)
        pose = tf.transform.translation.x, tf.transform.translation.y, yaw
        if raw or self.correction is None:
            return pose
        if self.get_clock().now().nanoseconds * 1e-9 - self.corrected_at > 2.0:
            self.correction = None
            return pose
        return compose(self.correction, pose)

    def placed(self, stamp):
        """Whether TF can say yet where the robot was at `stamp`. A scan
        mostly comes some 10 ms before its transform; placed by the latest
        one instead, it is out by what the robot has turned since."""
        return self.tf.can_transform(self.map_frame, self.base_frame, Time.from_msg(stamp))

    def match_scan(self):
        """With `scan_match`: fit the latest scan to the map near AMCL's
        pose, and keep the correction from AMCL's pose to the fit."""
        if not self.relocalising.acquire(blocking=False):
            return
        try:
            seen = self.scan_on_map()
            if seen is None or len(seen[0]) < 30:
                return
            pts, pose, _ = seen
            found, fit = self.relocaliser.search(pts, pose, window_m=0.25, window_rad=0.15)
            if fit >= 0.75 and fit >= self.relocaliser.fit(pts, pose):
                self.correction = compose(found, inverse(pose))
                self.corrected_at = self.get_clock().now().nanoseconds * 1e-9
        finally:
            self.relocalising.release()

    # --- staying on the map ----------------------------------------------

    def check_localisation(self):
        """With `relocalise`: when under 70 % of the scan is within 8 cm of
        the map's walls (a shove the odometry did not feel, or wheels
        turning a robot someone holds still), the pose within 1 m, at any
        heading, that fits best, if 75 % or more of the scan fits it, goes
        to AMCL as `/initialpose`, carried on by the odometry over the time
        the search took. Checked 4 times a second: held by someone, the
        pose was seen to turn 25-85 degrees a second, and to end up 180
        degrees out."""
        if not self.relocalising.acquire(blocking=False):
            return
        try:
            self.check_localisation_now()
        finally:
            self.relocalising.release()

    def scan_on_map(self):
        """The latest scan's returns in the robot's frame, the pose at its
        time, and the scan, or None (no map, scan or transform yet)."""
        with self.lock:
            scan, m = self.scan, self.map_msg
        if scan is None or m is None:
            return None
        if self.relocaliser is None or self.relocaliser_map is not m:
            data = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
            self.relocaliser = Relocaliser(
                data >= 65, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y)
            )
            self.relocaliser_map = m
        try:
            laser = self.tf.lookup_transform(self.base_frame, scan.header.frame_id, Time())
        except Exception:  # noqa: BLE001 (no TF yet)
            return None
        pose = self.pose(scan.header.stamp, raw=True)
        if pose is None:
            return None
        pts = scan_points(
            scan.ranges, scan.angle_min, scan.angle_increment,
            (laser.transform.translation.x, laser.transform.translation.y),
            range_max=min(scan.range_max, 3.5), laser_yaw=yaw_of(laser.transform.rotation),
        )
        return pts, pose, scan

    def check_localisation_now(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.relocalised_at < 0.5:
            return  # AMCL taking the last one
        seen = self.scan_on_map()
        if seen is None:
            return
        pts, pose, scan = seen
        if len(pts) < 30 or self.relocaliser.fit(pts, pose) >= 0.7:
            return
        before = self.relocaliser.fit(pts, pose)
        # Held while its wheels spun, the odometry's heading can have
        # turned right round: look at every heading within a metre.
        found, fit = self.relocaliser.search_wide(pts, pose)
        if fit < 0.75:
            return
        if self.send_pose(found, scan):
            self.get_logger().warn(
                f"relocalised: scan on the map {before:.0%} -> {fit:.0%}, moved"
                f" {math.hypot(found[0] - pose[0], found[1] - pose[1]):.2f} m,"
                f" {math.degrees(wrap(found[2] - pose[2])):+.1f} deg"
            )

    def send_pose(self, found, scan):
        """Hand AMCL `found` (the pose at `scan`'s time) as `/initialpose`."""
        # The search takes a while (seconds while the brain plans): carry
        # the pose found for the scan's time on by what the odometry has
        # moved since, and hand AMCL that, as of the odometry's latest.
        try:
            then = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time.from_msg(scan.header.stamp))
            latest = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time())
        except Exception:  # noqa: BLE001 (the scan's time has left the buffer)
            return False
        found = carried(found, pose2d(then), pose2d(latest))
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = latest.header.stamp
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(found[0]), float(found[1])
        msg.pose.pose.orientation.z = math.sin(found[2] / 2)
        msg.pose.pose.orientation.w = math.cos(found[2] / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05**2
        cov[35] = 0.03**2
        msg.pose.covariance = cov
        self.initial_pub.publish(msg)
        self.relocalised_at = self.get_clock().now().nanoseconds * 1e-9
        return True

    def at_goal_problem(self):
        """With `verify_goal`, standing at the goal: None if the scan fits
        the map (or there is nothing to check it with), "relocalised" if
        it did not but a pose nearby does and AMCL has it now, else why
        not (the error to abort with)."""
        if not self.verify_goal or self.cloud_topic:
            return None
        time.sleep(0.5)  # stand still before looking
        with self.relocalising:
            seen = self.scan_on_map()
            if seen is None:
                return None
            pts, pose, scan = seen
            if len(pts) < 30:
                return f"the laser sees {len(pts)} returns at the goal: knocked over or blocked"
            before = self.relocaliser.fit(pts, pose)
            if before >= 0.6:
                return None
            found, fit = self.relocaliser.search_wide(pts, pose)
            if fit < 0.75 or not self.send_pose(found, scan):
                return f"the scan does not fit the map at the goal ({before:.0%}, {fit:.0%} nearby): lost or knocked over"
        self.get_logger().warn(
            f"at the goal the scan fit the map {before:.0%}; relocalised to {fit:.0%},"
            f" {math.hypot(found[0] - pose[0], found[1] - pose[1]):.2f} m away"
        )
        time.sleep(1.0)  # AMCL taking it
        return "relocalised"

    # --- the brain --------------------------------------------------------

    def think(self, proc):
        """Feed the brain scans (at most 10 a second), asking for a plan
        every `replan_s`, until cleaned up."""

        # BRAIN_FRAMES=FILE: everything sent to the brain, one JSON a
        # line, to replay it (`nav_brain < FILE`).
        record = open(os.environ["BRAIN_FRAMES"], "w") if os.environ.get("BRAIN_FRAMES") else None

        def send(obj):
            line = json.dumps(obj) + "\n"
            proc.stdin.write(line)
            proc.stdin.flush()
            if record is not None:
                record.write(line)

        try:
            self.think_with(proc, send)
        except (BrokenPipeError, ValueError, json.JSONDecodeError):
            if not self.stop.is_set():
                raise

    def think_with(self, proc, send):
        last_scan = -math.inf
        last_plan = -math.inf
        last_pose, last_scan_prev = None, None
        waited, waited_since = None, 0.0
        while rclpy.ok() and not self.stop.is_set():
            with self.lock:
                scan, goal, m = self.scan, self.goal, self.map_msg
                # With its heading: the plan ends where the outline can turn to it.
                aim = goal if goal is None or self.goal_yaw is None else (*goal[:2], self.goal_yaw)
                map_due = m is not None and not self.map_sent
                if map_due:
                    self.map_sent = True
            if map_due:
                info = m.info
                send(
                    {
                        "map": {
                            "resolution": info.resolution,
                            "origin": [info.origin.position.x, info.origin.position.y],
                            "width": info.width,
                            "height": info.height,
                            "runs": self.with_keepout(m),
                        }
                    }
                )
            if aim != self.sent_goal:
                send({"goal": None if aim is None else list(aim)})
                self.sent_goal = aim
                last_plan = -math.inf
            with self.lock:
                footprint = self.footprint
                extra = round(min(self.loc_k * self.loc_sigma, self.loc_max), 2)
            if footprint and extra > 0.0:
                footprint = padded(footprint, extra)
            if footprint != self.sent_footprint:
                send({"footprint": footprint or []})
                self.sent_footprint = footprint
                last_plan = -math.inf
            if scan is None:
                time.sleep(0.01)
                continue
            t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
            if t - last_scan < 0.1 - 1e-6:
                time.sleep(0.005)
                continue
            if scan is not waited:
                waited, waited_since = scan, time.monotonic()
            late = not self.placed(scan.header.stamp)
            if late and time.monotonic() - waited_since < TF_WAIT_S:
                time.sleep(0.005)
                continue
            pose = self.pose(scan.header.stamp)
            if pose is None:
                time.sleep(0.01)
                continue
            self.unplaced += late
            last_scan = t
            x, y, yaw = pose
            with self.lock:
                bx, by = self.twist
                odom_at = self.odom_at
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = bx * c - by * s, bx * s + by * c
            if odom_at is None or t - odom_at > 0.5:
                # No /odom: the velocity from how the pose moved since the
                # last scan sent.
                vx, vy = (0.0, 0.0) if last_pose is None else (
                    (x - last_pose[0]) / (t - last_scan_prev),
                    (y - last_pose[1]) / (t - last_scan_prev),
                )
                # A jump in the pose (relocalised) is not a velocity.
                if math.hypot(vx, vy) > 2.0 * self.max_speed:
                    vx, vy = 0.0, 0.0
            last_pose, last_scan_prev = (x, y), t
            with self.lock:
                following = self.following
                request = self.path_requests.pop(0) if self.path_requests else None
            want_plan = goal is not None and not following and t - last_plan >= self.replan_s - 1e-6
            frame = {"t": t, "x": x, "y": y, "yaw": yaw, "vx": vx, "vy": vy, "plan": want_plan}
            if request is not None:
                frame["path_to"] = request["to"]
                if request["from"] is not None:
                    frame["path_from"] = request["from"]
            cap = self.speed_cap(x, y)
            if cap is not None:
                frame["max_speed"] = cap
            if self.cloud_topic:
                pts = self.points(scan)
                if pts is None:
                    if request is not None:
                        with self.lock:
                            self.path_requests.insert(0, request)
                    continue
                frame["points"], frame["lean"] = pts
            else:
                frame.update(
                    {
                        "angle_min": scan.angle_min,
                        "angle_increment": scan.angle_increment,
                        "range_max": scan.range_max,
                        "ranges": [r if math.isfinite(r) else None for r in scan.ranges],
                    }
                )
                try:  # turned round or off the middle, it sees people elsewhere
                    laser = self.tf.lookup_transform(self.base_frame, scan.header.frame_id, Time()).transform
                    frame["laser"] = [laser.translation.x, laser.translation.y, yaw_of(laser.rotation)]
                except Exception:  # noqa: BLE001 (TF does not say)
                    pass
            send(frame)
            self.publish_footprint(footprint or self.round, (x, y, yaw), scan.header.stamp)
            reply = json.loads(proc.stdout.readline())
            if request is not None:
                request["reply"] = reply
                request["done"].set()
            # How old the scan is once the brain has answered (s).
            lag = self.get_clock().now().nanoseconds * 1e-9 - t
            self.lags.append(lag)
            self.seen.append(len(reply.get("tracks", [])))
            if "plan" in reply:
                # Say why planning failed, once until it changes.
                if "plan_error" in reply and reply["plan_error"] != self.last_plan_error:
                    self.get_logger().warn(f"no plan: {reply['plan_error']}")
                # Plans that accept risk (the least-risk fallback's), counted.
                self.risky.append(reply.get("plan_risk", 0.0) > 0.05)
                with self.lock:
                    if self.goal == goal:
                        self.last_plan_error = reply.get("plan_error")
                        if self.last_plan_error is None:
                            self.plan_ok_at = self.get_clock().now().nanoseconds * 1e-9
            self.publish_people(reply.get("tracks", []), scan.header.stamp)
            with self.lock:
                self.people = (t, [q[:4] for q in reply.get("tracks", [])])
            if len(self.lags) == 200:
                self.lags.sort()
                self.get_logger().info(
                    f"scan to answer: median {self.lags[100]:.3f} s, 95th {self.lags[190]:.3f} s;"
                    f" people tracked: {sum(self.seen) / len(self.seen):.1f} a frame;"
                    f" plans over the risk threshold: {sum(self.risky)} of {len(self.risky)};"
                    f" scans placed by the latest transform: {self.unplaced}"
                    + (
                        f"; outline guard: halved {self.outline_stops[0]}, turn only {self.outline_stops[1]},"
                        f" escaped or stood {self.outline_stops[2]} of {self.outline_stops[3]} commands"
                        if self.outline_stops[3]
                        else ""
                    )
                )
                self.lags, self.seen, self.risky, self.unplaced = [], [], [], 0
            if want_plan:
                last_plan = t
                with self.lock:
                    if self.goal == goal and not self.following:
                        self.plan = reply.get("plan", [])
                        self.facing = reply.get("facing", [])
                self.publish_path(reply.get("plan", []), scan.header.stamp)

    def publish_footprint(self, outline, pose, stamp):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        msg = PolygonStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp
        msg.polygon.points = [
            Point32(x=float(x + c * px - s * py), y=float(y + s * px + c * py), z=0.0) for px, py in outline
        ]
        self.footprint_pub.publish(msg)

    def publish_people(self, tracks, stamp):
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp
        for x, y, vx, vy, *_ in tracks:
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            yaw = math.atan2(vy, vx)
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            msg.poses.append(p)
        self.people_pub.publish(msg)

    def publish_path(self, plan, stamp):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = stamp
        for _, x, y in plan:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    # --- following the plan ----------------------------------------------

    @staticmethod
    def at(plan, t):
        if t <= plan[0][0]:
            return plan[0][1], plan[0][2]
        for a, b in zip(plan, plan[1:]):
            if t <= b[0]:
                u = (t - a[0]) / max(b[0] - a[0], 1e-9)
                return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])
        return plan[-1][1], plan[-1][2]

    @staticmethod
    def on_path(plan, t, x, y, ahead_m):
        """For `tight_follow`: the point `ahead_m` along the plan's path
        past where it passes nearest (x, y), but no further than `ahead_m`
        past where the plan is at `t` (so the robot still waits where the
        plan waits), how far the path goes on from there (m), and the index
        of the plan point that ends the carrot's segment."""
        pts = [(px, py) for _, px, py in plan]
        s_at = [0.0]
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            s_at.append(s_at[-1] + math.hypot(bx - ax, by - ay))
        near, s_near, s_time = math.inf, 0.0, 0.0
        tx, ty = Brain.at(plan, t)
        for k, ((ax, ay), (bx, by)) in enumerate(zip(pts, pts[1:])):
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            if l2 < 1e-12:
                continue
            for (qx, qy), is_robot in (((x, y), True), ((tx, ty), False)):
                u = max(0.0, min(1.0, ((qx - ax) * dx + (qy - ay) * dy) / l2))
                d = math.hypot(ax + u * dx - qx, ay + u * dy - qy)
                if is_robot and d < near:
                    near, s_near = d, s_at[k] + u * math.sqrt(l2)
                elif not is_robot and d < 1e-6:
                    s_time = s_at[k] + u * math.sqrt(l2)
        want = min(s_near + ahead_m, max(s_time, s_near) + ahead_m, s_at[-1])
        for k in range(len(pts) - 1):
            if s_at[k + 1] >= want and s_at[k + 1] > s_at[k]:
                u = (want - s_at[k]) / (s_at[k + 1] - s_at[k])
                (ax, ay), (bx, by) = pts[k], pts[k + 1]
                return (ax + u * (bx - ax), ay + u * (by - ay)), s_at[-1] - s_near, k + 1
        return pts[-1], s_at[-1] - s_near, len(pts) - 1

    @staticmethod
    def heading_ahead(plan, t, x, y):
        """The direction to the first point of the plan, from `t` on, more
        than 0.3 m from (x, y); None if it stays within that."""
        for tt, px, py in plan:
            if tt >= t and math.hypot(px - x, py - y) > 0.3:
                return math.atan2(py - y, px - x)
        return None

    def publish_cmd(self, vx, vy, wz):
        if self.stamped:
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = self.base_frame
            twist = cmd.twist
        else:
            cmd = twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(cmd)

    def control(self):
        if not self.active:
            return
        with self.lock:
            behaviour = self.behaviour
        if behaviour is not None:
            self.publish_cmd(*behaviour)
            return
        if self.get_clock().now().nanoseconds * 1e-9 < self.slip_until:
            self.publish_cmd(0.0, 0.0, 0.0)  # wheels slipping: stop pushing
            return
        cmd = Twist()
        with self.lock:
            plan, facing, goal, goal_yaw = self.plan, self.facing, self.goal, self.goal_yaw
        pose = self.pose()
        if goal is not None and pose is not None and math.hypot(goal[0] - pose[0], goal[1] - pose[1]) <= self.goal_tol:
            # Arrived: turn in place to the goal's heading, if it has one.
            err = 0.0 if goal_yaw is None else wrap(goal_yaw - pose[2])
            if abs(err) > self.yaw_tol * 0.5:
                cmd.angular.z = max(-self.max_turn, min(self.max_turn, 2.0 * err))
        elif plan and goal is not None and pose is not None and self.foresee and self.footprint is None and not self.holonomic:
            cmd.linear.x, cmd.angular.z = self.foreseen(pose, plan)
        elif plan and goal is not None and pose is not None:
            t = self.get_clock().now().nanoseconds * 1e-9
            x, y, yaw = pose
            px, py = self.at(plan, t)
            nx, ny = self.at(plan, t + 0.2)
            vx = (nx - px) / 0.2 + self.kp * (px - x)
            vy = (ny - py) / 0.2 + self.kp * (py - y)
            speed = math.hypot(vx, vy)
            cap = self.speed_cap(x, y)
            vmax = self.max_speed if cap is None else min(self.max_speed, cap)
            if speed > vmax:
                vx, vy, speed = vx / speed * vmax, vy / speed * vmax, vmax
            tight = self.tight_follow and self.footprint is not None and not self.holonomic
            if tight and speed > 0.05:
                # Along the path, not the clock: turn on the spot where the
                # heading is off by more than 20 degrees (as the planner
                # checked the outline turning), else drive at the carrot.
                (cx, cy), left, k = self.on_path(plan, t, x, y, 0.2)
                if left < 0.2 and math.hypot(cx - x, cy - y) < 0.15 and len(facing) == len(plan):
                    # Near the end: hold the goal's heading (the plan's, if
                    # none; the plan ends only where it can turn to it) and
                    # close the gap along the body, rather than turn to point
                    # at a goal a few centimetres to one side, or to face a
                    # replanned move of a few centimetres.
                    err = wrap((facing[k] if goal_yaw is None else goal_yaw) - yaw)
                    on = math.cos(yaw) * (cx - x) + math.sin(yaw) * (cy - y)
                    if not self.reverse:
                        on = max(on, 0.0)
                    cmd.angular.z = max(-self.max_turn, min(self.max_turn, 2.0 * err))
                    if abs(err) < math.radians(20.0):
                        cmd.linear.x = max(-0.1, min(0.1, 2.0 * on)) * math.cos(err)
                elif math.hypot(cx - x, cy - y) > 0.03:
                    way = math.atan2(cy - y, cx - x)
                    err = wrap(way - yaw)
                    if self.reverse and len(facing) == len(plan):
                        # Forward or back as the plan has it (it checked
                        # the outline facing that way).
                        self.backing = abs(wrap(facing[k] - way)) > math.pi / 2
                        if self.backing:
                            err = wrap(err - math.pi)
                    elif self.reverse:
                        self.backing = abs(err) > math.radians(80.0 if self.backing else 100.0)
                        if self.backing:
                            err = wrap(err - math.pi)
                    cmd.angular.z = max(-self.max_turn, min(self.max_turn, 2.0 * err))
                    if abs(err) < math.radians(20.0):
                        go = min(speed, max(left, 0.0) / 0.5 + 0.05) * math.cos(err)
                        cmd.linear.x = -go if self.reverse and self.backing else go
            elif speed > 0.05:
                err = wrap(math.atan2(vy, vx) - yaw)
                turn = max(-self.max_turn, min(self.max_turn, 2.0 * err))
                if self.holonomic:
                    c, s = math.cos(yaw), math.sin(yaw)
                    cmd.linear.x = c * vx + s * vy
                    cmd.linear.y = -s * vx + c * vy
                else:
                    if self.lookahead_s > 0.0:
                        # Steer for where the plan will be a little ahead,
                        # to start each turn before the plan does.
                        lx, ly = self.at(plan, t + self.lookahead_s)
                        if math.hypot(lx - x, ly - y) > 0.1:
                            err = wrap(math.atan2(ly - y, lx - x) - yaw)
                            turn = max(-self.max_turn, min(self.max_turn, 2.0 * err))
                    if self.reverse:
                        # Back up where the plan goes behind; switch at
                        # 100 and 80 degrees so as not to dither.
                        self.backing = abs(err) > math.radians(80.0 if self.backing else 100.0)
                        if self.backing:
                            err = wrap(err - math.pi)
                            turn = max(-self.max_turn, min(self.max_turn, 2.0 * err))
                    sign = -1.0 if self.reverse and self.backing else 1.0
                    cmd.linear.x = sign * speed * max(math.cos(err), 0.0)
                cmd.angular.z = turn
            elif self.pre_turn and not self.holonomic:
                # Waiting: face where the plan goes next, so as to set off,
                # or dodge, without turning first.
                ahead = self.heading_ahead(plan, t, x, y)
                if ahead is not None:
                    err = wrap(ahead - yaw)
                    if self.reverse and abs(err) > math.pi / 2:
                        err = wrap(err - math.pi)  # set off backward
                    cmd.angular.z = max(-self.max_turn, min(self.max_turn, 2.0 * err))
        self.publish_cmd(*self.guarded(pose, cmd.linear.x, cmd.linear.y, cmd.angular.z))

    def wall_points(self):
        """The map's wall cells' centres (n x 2), and the cell size."""
        with self.lock:
            m = self.map_msg
        if m is None:
            return None, None
        if self.walls[0] is not m:
            info = m.info
            data = np.array(m.data, dtype=np.int16).reshape(info.height, info.width)
            j, i = np.nonzero(data >= 50)
            pts = np.stack([i + 0.5, j + 0.5], 1) * info.resolution
            self.walls = (m, pts + [info.origin.position.x, info.origin.position.y])
        return self.walls[1], self.walls[0].info.resolution

    def foreseen(self, pose, plan):
        """With `foresee`: the command that does best, played forward."""
        with self.lock:
            m, (seen, people), moving = self.map_msg, self.people, (self.twist[0], self.turning)
        if m is None:
            return 0.0, 0.0
        if self.wall_cells[0] is not m:
            info = m.info
            cells = np.argwhere(np.array(m.data, dtype=np.int16).reshape(info.height, info.width) >= 50)
            self.wall_cells = (m, Walls(cells, info.resolution, (info.origin.position.x, info.origin.position.y)))
        cap = self.speed_cap(pose[0], pose[1])
        fastest = self.max_speed if cap is None else min(self.max_speed, cap)
        robot = {"slowest": -fastest if self.reverse else 0.0, "fastest": fastest, "turn": self.max_turn, "accel": self.accel,
                 "turn_accel": self.turn_accel, "radius": self.radius, "seen": seen}  # fmt: skip
        t = self.get_clock().now().nanoseconds * 1e-9
        return foresee(pose, moving, plan, t, people, self.wall_cells[1], robot)

    def guarded(self, pose, vx, vy, wz):
        """The command, unless played forward it brings the footprint's
        outline nearer a wall than `outline_margin` (or, inside that, nearer
        than it is now): then at half the speed or turning only, the first
        that does not; else, of small moves and turns on the spot, the one
        that takes the outline furthest from the walls, if that is further
        than now; else standing."""
        with self.lock:
            outline = self.footprint
        if not self.outline_guard or outline is None or pose is None or vx == vy == wz == 0.0:
            return vx, vy, wz
        walls, res = self.wall_points()
        if walls is None:
            return vx, vy, wz
        self.outline_stops[3] += 1
        now = outline_gap(outline, walls, res, [pose])
        need = min(now, self.outline_margin) - 0.002
        ahead = lambda c: outline_gap(outline, walls, res, rollout(pose, c, self.outline_horizon))
        for k, cmd in enumerate(((vx, vy, wz), (vx * 0.5, vy * 0.5, wz), (0.0, 0.0, wz))):
            if ahead(cmd) >= need:
                if k:
                    self.outline_stops[k - 1] += 1
                return cmd
        self.outline_stops[2] += 1
        escapes = [(v, 0.0, w) for v in (-0.1, 0.0, 0.1) for w in (-0.5, 0.0, 0.5) if v or w]
        gap, cmd = max((ahead(c), c) for c in escapes)
        return cmd if gap > now + 0.002 else (0.0, 0.0, 0.0)

    # --- Nav2's actions ---------------------------------------------------

    def navigate(self, handle):
        return self.drive(handle, [handle.request.pose], NavigateToPose)

    def navigate_through(self, handle):
        return self.drive(handle, list(handle.request.poses), NavigateThroughPoses)

    def remaining(self, plan, goal, pose, now):
        """(distance along the plan from now, then on to the goal; time to
        the plan's end if it ends at the goal, else at full speed)."""
        pts = [(x, y) for t, x, y in plan if t >= now]
        if not pts:
            d = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
            return d, d / max(self.max_speed, 1e-6)
        d = math.hypot(pts[0][0] - pose[0], pts[0][1] - pose[1])
        d += sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        rest = math.hypot(goal[0] - pts[-1][0], goal[1] - pts[-1][1])
        return d + rest, max(plan[-1][0] - now, 0.0) + rest / max(self.max_speed, 1e-6)

    def drive(self, handle, poses, action):
        """Go to each pose in turn (passing the ones before the last within
        `through_tolerance`), with Nav2's feedback and result."""
        result = action.Result()
        goals = [self.in_map(p) for p in poses]
        if not goals or any(g is None for g in goals):
            result.error_code = E.TF_ERROR if goals else E.UNKNOWN
            result.error_msg = "no transform to the map frame" if goals else "no poses"
            handle.abort()
            return result
        feedback = action.Feedback()
        start = self.get_clock().now().nanoseconds * 1e-9
        verified = 0  # relocalised at the goal, times
        for i, (gx, gy, gyaw) in enumerate(goals):
            last = i == len(goals) - 1
            task = self.set_goal((gx, gy), gyaw if last else None)
            while True:
                time.sleep(0.02)
                if not rclpy.ok():
                    return result
                now = self.get_clock().now().nanoseconds * 1e-9
                with self.lock:
                    stale = self.task != task
                    plan, error = self.plan, self.last_plan_error
                    failing = now - max(self.plan_ok_at, self.goal_set_at)
                if handle.is_cancel_requested:
                    if not stale:
                        self.set_goal(None)
                    handle.canceled()
                    return result
                if stale or not self.active:
                    # A newer goal took over, or the node was deactivated.
                    handle.abort()
                    return result
                if error is not None and failing > self.failure_tol:
                    self.set_goal(None)
                    result.error_code = next((c for k, c in PLAN_ERRORS if k in error), E.NO_VALID_PATH)
                    result.error_msg = error
                    handle.abort()
                    return result
                pose = self.pose()
                if pose is None:
                    continue
                d = math.hypot(gx - pose[0], gy - pose[1])
                dist, eta = self.remaining(plan, (gx, gy), pose, now)
                for (ax, ay, _), (bx, by, _) in zip(goals[i:], goals[i + 1 :]):
                    dist += math.hypot(bx - ax, by - ay)
                    eta += math.hypot(bx - ax, by - ay) / max(self.max_speed, 1e-6)
                feedback.current_pose.header.frame_id = self.map_frame
                feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
                feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y = pose[0], pose[1]
                feedback.current_pose.pose.orientation.z = math.sin(pose[2] / 2)
                feedback.current_pose.pose.orientation.w = math.cos(pose[2] / 2)
                feedback.navigation_time = duration(now - start)
                feedback.estimated_time_remaining = duration(eta)
                feedback.distance_remaining = float(dist)
                feedback.number_of_recoveries = 0
                if action is NavigateThroughPoses:
                    feedback.number_of_poses_remaining = len(goals) - i
                handle.publish_feedback(feedback)
                if not last and d <= self.through_tol:
                    break
                yaw_ok = gyaw is None or not self.use_goal_yaw or abs(wrap(gyaw - pose[2])) <= self.yaw_tol
                if last and d <= self.goal_tol and yaw_ok:
                    self.set_goal(None)
                    problem = self.at_goal_problem()
                    if problem == "relocalised" and verified < 2:
                        verified += 1
                        task = self.set_goal((gx, gy), gyaw)
                        continue
                    if problem is not None:
                        result.error_code, result.error_msg = E.UNKNOWN, problem
                        handle.abort()
                        return result
                    handle.succeed()
                    return result
        return result


    # --- Nav2's planner, controller and behaviour servers ------------------

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def path_msg(self, points, stamp=None):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = stamp or self.get_clock().now().to_msg()
        for k, (_, x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            # Facing the way the path goes (the last pose as the one before).
            j = min(k + 1, len(points) - 1)
            i = j - 1 if j > 0 else 0
            yaw = math.atan2(points[j][2] - points[i][2], points[j][1] - points[i][1]) if j > i else 0.0
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        return path

    def compute_path(self, handle):
        """ComputePathToPose: the brain's path from the robot (or `start`,
        with `use_start`) to `goal`, around where people will be, without
        changing what the robot is doing."""
        req = handle.request
        result = ComputePathToPose.Result()
        goal = self.in_map(req.goal)
        start = self.in_map(req.start) if req.use_start else None
        if goal is None or (req.use_start and start is None):
            result.error_code, result.error_msg = E.TF_ERROR, "no transform to the map frame"
            handle.abort()
            return result
        request = {"to": list(goal[:2]), "from": None if start is None else list(start[:2]), "done": threading.Event()}
        with self.lock:
            self.path_requests.append(request)
        t0 = time.monotonic()
        while not request["done"].wait(0.05):
            if not rclpy.ok() or not self.active or time.monotonic() - t0 > 10.0:
                with self.lock:
                    if request in self.path_requests:
                        self.path_requests.remove(request)
                result.error_code, result.error_msg = E.TIMEOUT, "the brain did not answer (no scan?)"
                handle.abort()
                return result
        reply = request["reply"]
        result.planning_time = duration(reply.get("path_ms", 0.0) * 1e-3)
        if reply.get("path_error"):
            error = reply["path_error"]
            result.error_code = next((c for k, c in PLAN_ERRORS if k in error), E.NO_VALID_PATH)
            result.error_msg = error
            handle.abort()
            return result
        result.path = self.path_msg(reply["path"])
        handle.succeed()
        return result

    def follow_path(self, handle):
        """FollowPath: follow the given path at up to `max_speed` (speed
        zones and the collision monitor still apply), ending at its last
        pose and heading; no planning around people meanwhile."""
        F = FollowPath.Result
        result = FollowPath.Result()
        poses = [self.in_map(p) for p in handle.request.path.poses]
        if not poses or any(p is None for p in poses):
            result.error_code = F.INVALID_PATH if not poses else F.TF_ERROR
            result.error_msg = "empty path" if not poses else "no transform to the map frame"
            handle.abort()
            return result
        pose = self.pose()
        if pose is None:
            result.error_code, result.error_msg = F.TF_ERROR, "no robot pose"
            handle.abort()
            return result
        # Timed at full speed from where the robot is, along the path.
        t = self.now_s()
        timed, prev = [], (pose[0], pose[1])
        for x, y, _ in poses:
            t += math.hypot(x - prev[0], y - prev[1]) / max(self.max_speed, 1e-6)
            timed.append([t, x, y])
            prev = (x, y)
        gx, gy, gyaw = poses[-1]
        task = self.set_goal((gx, gy), gyaw)
        with self.lock:
            self.following = True
            self.plan = timed
        self.publish_path(timed, self.get_clock().now().to_msg())
        feedback = FollowPath.Feedback()
        progress_at, progress_pose = self.now_s(), pose
        while rclpy.ok():
            time.sleep(0.02)
            with self.lock:
                stale = self.task != task
            if handle.is_cancel_requested:
                if not stale:
                    self.set_goal(None)
                handle.canceled()
                return result
            if stale or not self.active:
                handle.abort()
                return result
            pose = self.pose()
            if pose is None:
                continue
            d = math.hypot(gx - pose[0], gy - pose[1])
            with self.lock:
                bx, by = self.twist
            feedback.distance_to_goal, feedback.speed = float(d), float(math.hypot(bx, by))
            handle.publish_feedback(feedback)
            yaw_ok = not self.use_goal_yaw or abs(wrap(gyaw - pose[2])) <= self.yaw_tol
            if d <= self.goal_tol and yaw_ok:
                self.set_goal(None)
                handle.succeed()
                return result
            # Progress: 0.1 m (or a turn at the end) every 10 s.
            if math.hypot(pose[0] - progress_pose[0], pose[1] - progress_pose[1]) > 0.1 or d <= self.goal_tol:
                progress_at, progress_pose = self.now_s(), pose
            elif self.now_s() - progress_at > 10.0:
                self.set_goal(None)
                result.error_code, result.error_msg = F.FAILED_TO_MAKE_PROGRESS, "no progress for 10 s"
                handle.abort()
                return result
        return result

    def run_behaviour(self, handle, action, cmd, done, progress, allowance):
        """Command `cmd` until `done(pose)` or `allowance` s, with
        `progress(pose)` as feedback; Nav2's behaviour result."""
        result = action.Result()
        codes = action.Result
        start = self.pose()
        if start is None:
            result.error_code, result.error_msg = codes.TF_ERROR, "no robot pose"
            handle.abort()
            return result
        task = self.set_goal(None)
        with self.lock:
            self.behaviour = cmd
        t0 = self.now_s()
        feedback = action.Feedback()
        try:
            while rclpy.ok():
                time.sleep(0.02)
                with self.lock:
                    stale = self.task != task
                elapsed = self.now_s() - t0
                result.total_elapsed_time = duration(elapsed)
                if handle.is_cancel_requested:
                    handle.canceled()
                    return result
                if stale or not self.active:
                    handle.abort()
                    return result
                pose = self.pose()
                if pose is None:
                    continue
                travelled = progress(start, pose)
                if action is Spin:
                    feedback.angular_distance_traveled = float(travelled)
                else:
                    feedback.distance_traveled = float(travelled)
                handle.publish_feedback(feedback)
                if done(start, pose):
                    handle.succeed()
                    return result
                if allowance > 0.0 and elapsed > allowance:
                    result.error_code, result.error_msg = codes.TIMEOUT, "time allowance exceeded"
                    handle.abort()
                    return result
            return result
        finally:
            with self.lock:
                if self.task == task:
                    self.behaviour = None
            self.publish_cmd(0.0, 0.0, 0.0)

    def spin(self, handle):
        """Spin: turn in place by `target_yaw` (rad, signed)."""
        target = float(handle.request.target_yaw)
        allowance = handle.request.time_allowance.sec + handle.request.time_allowance.nanosec * 1e-9
        turned = {"last": None, "sum": 0.0}

        def progress(start, pose):
            last = turned["last"] if turned["last"] is not None else start[2]
            turned["sum"] += wrap(pose[2] - last)
            turned["last"] = pose[2]
            return abs(turned["sum"])

        def done(start, pose):
            return abs(turned["sum"]) >= abs(target) - 0.02

        sign = 1.0 if target >= 0.0 else -1.0
        cmd = (0.0, 0.0, sign * min(self.max_turn, 1.0))
        return self.run_behaviour(handle, Spin, cmd, done, progress, allowance)

    def drive_straight(self, handle, action, direction):
        """BackUp / DriveOnHeading: drive straight (back or ahead) by
        `target.x` m at `speed`."""
        req = handle.request
        dist = abs(req.target.x)
        speed = min(abs(req.speed), self.max_speed)
        allowance = req.time_allowance.sec + req.time_allowance.nanosec * 1e-9
        if dist <= 0.0 or speed <= 0.0 or (action is DriveOnHeading and (req.target.x < 0) != (req.speed < 0)):
            result = action.Result()
            result.error_code = action.Result.INVALID_INPUT
            result.error_msg = "distance and speed must be non-zero (and of one sign)"
            handle.abort()
            return result
        if action is DriveOnHeading and req.target.x < 0:
            direction = -1.0

        def progress(start, pose):
            return math.hypot(pose[0] - start[0], pose[1] - start[1])

        def done(start, pose):
            return progress(start, pose) >= dist

        return self.run_behaviour(handle, action, (direction * speed, 0.0, 0.0), done, progress, allowance)


class Paced(MultiThreadedExecutor):
    """Takes what has come every `PACE_S`. rclpy builds its whole wait set
    anew for every wake, and a simulation's /clock alone wakes it hundreds
    of times a second: that took 88 % of the node's time, and TF came to it
    too late to place the scans."""

    PACE_S = 0.01

    def _wait_for_ready_callbacks(self, *args, **kwargs):
        time.sleep(self.PACE_S)
        yield from super()._wait_for_ready_callbacks(*args, **kwargs)


def main():
    rclpy.init()
    node = Brain()
    ex = Paced(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.end_brain()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
