#!/usr/bin/env python3
"""Bridge between plain ROS 2 (`/cmd_vel`, `/odom`, TF) and the Unitree Go2's
own ROS 2 interface (unitreerobotics/unitree_ros2), so `brain_node.py` (or
anything that speaks `/cmd_vel`) can walk the Go2.

- `/cmd_vel` (geometry_msgs/Twist, body frame) -> `/api/sport/request`
  (unitree_api/Request): sport API `Move` (id 1008) with the parameter
  `{"x": vx, "y": vy, "z": yaw rate}`, as Unitree's `SportClient::Move`
  builds it; `StopMove` (id 1003) once when commands stop for
  `cmd_timeout` s, and on shutdown.
- `body_pose` (geometry_msgs/Pose, its orientation alone) -> sport API
  `Euler` (id 1007), `{"x": roll, "y": pitch, "z": yaw}`: how the body is
  turned on its legs, as `brain_node` with `--nod` asks for. Sent when it
  changes. Look the id up in your `unitree_api` before you use this: unlike
  the rest here, it was not checked against Unitree's definitions.
- `sportmodestate` (unitree_go/SportModeState: `position` and `velocity` in
  the odometry frame, yaw from `imu_state.rpy`, `yaw_speed`) -> `/odom`
  (nav_msgs/Odometry, twist in the body frame) and TF `odom` -> `base_link`.

The laser and the map are not here: the Go2's lidar publishes a point cloud
(`utlidar/cloud`), which `pointcloud_to_laserscan` turns into `/scan`, and
a SLAM node (e.g. slam_toolbox) gives `/map` and TF `map` -> `odom`.

    python3 scripts/ros2/go2_sport_bridge.py --ros-args -p state_topic:=sportmodestate

Parameters: `state_topic` (sportmodestate; `lf/sportmodestate` is the
low-rate one), `odom_frame` (odom), `base_frame` (base_link), `cmd_timeout`
(0.5 s), `max_vx`, `max_vy`, `max_wz` (1.0 m/s, 1.0 m/s, 2.0 rad/s: limits
applied to every command, to set for the robot and the place).

Checked against Unitree's message definitions and in the THÖR simulator
(`NAV2_UNITREE=1 scripts/nav2_thor.py`), not on a Go2.
"""

import json
import math

import rclpy
from geometry_msgs.msg import Pose, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

API_MOVE = 1008
API_STOP_MOVE = 1003
API_EULER = 1007


def move_request(vx, vy, wz):
    """The sport API request that walks at (vx, vy) m/s in the body frame,
    turning at wz rad/s."""
    req = Request()
    req.header.identity.api_id = API_MOVE
    req.parameter = json.dumps({"x": float(vx), "y": float(vy), "z": float(wz)})
    return req


def stop_request():
    req = Request()
    req.header.identity.api_id = API_STOP_MOVE
    return req


def euler_request(q):
    """Turns the body on its legs as the quaternion `q`, as far as a Go2 can."""
    pitch = math.asin(clamp(2 * (q.w * q.y - q.z * q.x), 1.0))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    req = Request()
    req.header.identity.api_id = API_EULER
    req.parameter = json.dumps({"x": clamp(roll, 0.75), "y": clamp(pitch, 0.75), "z": clamp(yaw, 0.6)})
    return req


def clamp(v, limit):
    return max(-limit, min(limit, v))


def body_twist(state):
    """(vx, vy) in the body frame and the yaw rate, from a SportModeState
    whose velocity is in the odometry frame."""
    yaw = float(state.imu_state.rpy[2])
    c, s = math.cos(yaw), math.sin(yaw)
    wx, wy = float(state.velocity[0]), float(state.velocity[1])
    return c * wx + s * wy, -s * wx + c * wy, float(state.yaw_speed)


class SportBridge(Node):
    def __init__(self):
        super().__init__("go2_sport_bridge")
        p = self.declare_parameter
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.cmd_timeout = p("cmd_timeout", 0.5).value
        self.max = (p("max_vx", 1.0).value, p("max_vy", 1.0).value, p("max_wz", 2.0).value)
        state_topic = p("state_topic", "sportmodestate").value
        self.req_pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Pose, "body_pose", self.on_body, 10)
        self.create_subscription(SportModeState, state_topic, self.on_state, 10)
        self.body = (0.0, 0.0, 0.0, 1.0)
        self.last_cmd = None  # clock time (ns) of the last /cmd_vel
        self.create_timer(0.1, self.watchdog)

    def on_cmd(self, msg):
        vx = clamp(msg.linear.x, self.max[0])
        vy = clamp(msg.linear.y, self.max[1])
        wz = clamp(msg.angular.z, self.max[2])
        self.req_pub.publish(move_request(vx, vy, wz))
        self.last_cmd = self.get_clock().now().nanoseconds

    def on_body(self, msg):
        q = msg.orientation
        now = (q.x, q.y, q.z, q.w)
        if now != self.body:
            self.req_pub.publish(euler_request(q))
            self.body = now

    def watchdog(self):
        if self.last_cmd is None:
            return
        if (self.get_clock().now().nanoseconds - self.last_cmd) * 1e-9 > self.cmd_timeout:
            self.req_pub.publish(stop_request())
            self.last_cmd = None

    def on_state(self, state):
        now = self.get_clock().now().to_msg()
        yaw = float(state.imu_state.rpy[2])
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = float(state.position[0])
        tf.transform.translation.y = float(state.position[1])
        tf.transform.rotation.z, tf.transform.rotation.w = q[2], q[3]
        self.tf.sendTransform(tf)
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = tf.transform.translation.x
        o.pose.pose.position.y = tf.transform.translation.y
        o.pose.pose.orientation = tf.transform.rotation
        vx, vy, wz = body_twist(state)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
        self.odom_pub.publish(o)


def main():
    rclpy.init()
    node = SportBridge()
    try:
        rclpy.spin(node)
    finally:
        if rclpy.ok():
            node.req_pub.publish(stop_request())
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
