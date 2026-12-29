#!/usr/bin/env python3
"""People walking in Nav2's TurtleBot3 Gazebo world (`tb3_sandbox`).

Spawns a few people (cylinders 0.2 m in radius, 1.7 m tall, which the
waffle's laser sees) and walks them to and fro along the lanes between the
pillars, at walking pace, by setting their pose in Gazebo every 0.05 s of
sim time. By default they do not react to the robot: what they do is the
same whatever navigates, so Nav2 and the brain meet the same people.
With `give_way_m` (0: off) a person stands while the robot (where Gazebo
has it, `tb3_robot.py`) is within that distance in front of them (within
70 degrees of the way they walk), and walks on once it is not: people
who make room, as on THÖR and CrowdBot, though only by waiting.

With TB3_SHINS=1 they are two legs each instead (0.06 m in radius, walking),
which is what a laser this low meets of people; touching them is scored as
before, by the 0.2 m round them.

They stand still until a message on `/people_start` (std_msgs/Empty), and
then walk by the sim clock from that moment. Publishes where they are on
`/people_truth` (PoseArray, map frame; the
map and Gazebo's world share their origin in this world) for scoring.

    python3.12 scripts/ros2/tb3_people.py --ros-args -p use_sim_time:=true

Needs Gazebo running (`tb3_simulation_launch.py` or `tb3_brain.launch.py`)
and starts its own bridge for Gazebo's `set_pose` service.
"""

import math
import os
import random
import signal
import subprocess
import sys

import rclpy
from geometry_msgs.msg import Pose, PoseArray

import tb3_robot
import tb3_scene
from rclpy.node import Node
from std_msgs.msg import Empty
from ros_gz_interfaces.srv import SetEntityPose

RADIUS_M = 0.2
SPEED_MPS = 0.8
# Lanes (from, to): the corridors between the pillars at -1.1, 0, 1.1 m.
LANES = [
    ((-2.0, 0.55), (2.0, 0.55)),
    ((-0.55, -2.0), (-0.55, 2.0)),
    ((0.55, 2.0), (0.55, -2.0)),
]
# Where along its lane each person starts (fraction of a round trip).
PHASES = [0.0, 0.35, 0.7]
# TB3_PEOPLE_START=N: somewhere else along their lanes, as `tb3_light.py`'s
# start N (0: as above).
if START := int(os.environ.get("TB3_PEOPLE_START", "0")):
    _rng = random.Random(START)
    PHASES = [_rng.random() for _ in PHASES]
# How long (s) they stand at each end of their lane before turning back.
PAUSE_S = 0.0
# TB3_SCENE=corridor: one person, to and fro through the corridor
# (tb3_scene.py) from its east end, standing a while outside each end:
# the corridor is free for a while after they come out of it.
if tb3_scene.name() == "corridor":
    LANES = [tb3_scene.CORRIDOR_LANE]
    PHASES = [0.0]
    PAUSE_S = tb3_scene.CORRIDOR_PAUSE_S
# TB3_SHINS=1: a leg's radius, how far to a side of the person, how far a step
# takes it before and behind them, and what two steps cover (m), as
# `tb3_light.py --shins`.
SHINS = os.environ.get("TB3_SHINS", "0") != "0"
SHIN_M, APART_M, STEP_M, STRIDE_M = 0.06, 0.1, 0.2, 1.1
SDF = """<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>
<link name="body"><pose>0 0 0.85 0 0 0</pose>
<collision name="c"><geometry><cylinder><radius>{r}</radius><length>1.7</length></cylinder></geometry></collision>
<visual name="v"><geometry><cylinder><radius>{r}</radius><length>1.7</length></cylinder></geometry></visual>
</link></model></sdf>"""


def where(k, t):
    """Person k at sim time t (s): to and fro along its lane."""
    return along(k, t * SPEED_MPS)[:2]


def along(k, walked_m):
    """Person k having walked `walked_m` from their start (standing at an
    end counts as walking on at `SPEED_MPS`): (x, y, the unit vector of the
    way they walk, or will when they set off again)."""
    (ax, ay), (bx, by) = LANES[k]
    length = math.hypot(bx - ax, by - ay)
    pause = PAUSE_S * SPEED_MPS
    cycle = 2 * (length + pause)
    s = (walked_m + PHASES[k] * cycle) % cycle
    if s < length:
        f, sign = s / length, 1.0
    elif s < length + pause:
        f, sign = 1.0, -1.0
    elif s < 2 * length + pause:
        f, sign = 1.0 - (s - length - pause) / length, -1.0
    else:
        f, sign = 0.0, 1.0
    return ax + (bx - ax) * f, ay + (by - ay) * f, (sign * (bx - ax) / length, sign * (by - ay) / length)


def models(k, walked_m):
    """What stands in Gazebo for person k: (name, x, y, radius)."""
    x, y, (ux, uy) = along(k, walked_m)
    if not SHINS:
        return [(f"person{k}", x, y, RADIUS_M)]
    # By how far along the lane they are, so that who stands stands still.
    gone = math.hypot(x - LANES[k][0][0], y - LANES[k][0][1])
    swing = STEP_M * math.sin(2 * math.pi * gone / STRIDE_M)
    return [(f"person{k}_{name}", x + side * (swing * ux - APART_M * uy), y + side * (swing * uy + APART_M * ux), SHIN_M)
            for name, side in (("left", 1), ("right", -1))]


class People(Node):
    def __init__(self):
        super().__init__("tb3_people")
        self.world = self.declare_parameter("world", "default").value
        self.client = self.create_client(SetEntityPose, f"/world/{self.world}/set_pose")
        self.pub = self.create_publisher(PoseArray, "/people_truth", 10)
        self.pending = 0
        self.give_way = self.declare_parameter("give_way_m", 0.0).value
        self.walked = [0.0] * len(LANES)
        self.last = None
        self.robot = None
        self.create_subscription(Pose, tb3_robot.TRUTH_TOPIC,
                                 lambda m: setattr(self, "robot", (m.position.x, m.position.y)), 10)
        # They stand at their starts until `/people_start`, then walk from
        # there by the sim clock: every run meets them the same way.
        self.started = None
        self.create_subscription(Empty, "/people_start", self.start, 10)
        self.create_timer(0.05, self.step)

    def start(self, _):
        if self.started is None:
            self.started = self.get_clock().now().nanoseconds * 1e-9

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        dt = 0.0 if self.started is None or self.last is None else now - self.last
        self.last = now if self.started is not None else None
        msg = PoseArray()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for k in range(len(LANES)):
            x, y, (ux, uy) = along(k, self.walked[k])
            if self.give_way > 0.0 and self.robot is not None:
                rx, ry = self.robot[0] - x, self.robot[1] - y
                d = math.hypot(rx, ry)
                if d < self.give_way and rx * ux + ry * uy > d * math.cos(math.radians(70.0)):
                    dt_k = 0.0  # the robot is in the way: wait
                else:
                    dt_k = dt
            else:
                dt_k = dt
            self.walked[k] += dt_k * SPEED_MPS
            p = Pose()
            p.position.x, p.position.y = x, y
            p.orientation.w = 1.0
            msg.poses.append(p)
            for name, mx, my, _ in models(k, self.walked[k]):
                if not self.client.service_is_ready() or self.pending >= 3 * len(LANES) * (1 + SHINS):
                    break
                req = SetEntityPose.Request()
                req.entity.name = name
                req.entity.type = req.entity.MODEL
                req.pose.position.x, req.pose.position.y = mx, my
                req.pose.orientation.w = 1.0
                self.pending += 1
                self.client.call_async(req).add_done_callback(self.done)
        self.pub.publish(msg)

    def done(self, _):
        self.pending -= 1


def main():
    world = "default"
    procs = []
    tb3_scene.spawn_walls(world)
    for name, x, y, radius in [m for k in range(len(LANES)) for m in models(k, 0.0)]:
        subprocess.run(
            ["/opt/ros/jazzy/lib/ros_gz_sim/create", "-world", world, "-name", name,
             "-string", SDF.format(name=name, r=radius), "-x", str(x), "-y", str(y), "-z", "0.0"],
            check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
    procs.append(subprocess.Popen(
        ["/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
         f"/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose"],
    ))  # in this process's group: stopping the group stops it too
    rclpy.init(args=sys.argv)
    node = People()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        for p in procs:
            p.send_signal(signal.SIGINT)
            p.wait(10)


if __name__ == "__main__":
    main()
