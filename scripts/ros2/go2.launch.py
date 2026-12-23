"""Everything between a Unitree Go2 (unitree_ros2) and a goal, in one launch:

- `pointcloud_to_laserscan`: the lidar's cloud (`utlidar/cloud`) to `/scan`,
  points between `min_height` and `max_height` (m) of `base_link`;
- `slam_toolbox` (online, async): `/map` and TF `map` -> `odom`
  (`slam:=false` when something else gives them);
- `go2_sport_bridge.py`: `/cmd_vel` to sport API requests, `sportmodestate`
  to `/odom` and TF `odom` -> `base_link`;
- `brain_node.py`, or the Rust node, `ros2/brain_node`, where it has been
  built: the space-time brain (`examples/nav_brain.rs`), which
  answers `NavigateToPose` and `/goal_pose`.

    cargo build --release --example nav_brain --features navigation,perception
    ros2 launch scripts/ros2/go2.launch.py
    ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \\
        "{header: {frame_id: map}, pose: {position: {x: 3.0, y: 0.0}}}"

SLAM maps people who stand still as walls: map the place while it is empty
(save the pose graph with slam_toolbox's `serialize_map` service and the map
as a map_server yaml), then run with
`slam_mode:=localization map_file:=PATH map:=PATH.yaml`: slam_toolbox
localises on the pose graph and map_server serves the empty map on `/map`
(slam_toolbox's own map, which has the people in it, goes to `/slam_map`).

Arguments: `node` (the Rust node's executable, or `python`),
`brain` (target/release/examples/nav_brain), `brain_args`
(`--radius 0.35`), `slam` (true), `slam_mode` (mapping), `map_file` (''),
`map` ('', a map_server yaml), `cloud_topic` (utlidar/cloud),
`state_topic` (sportmodestate), `min_height` / `max_height` (-0.2 / 0.5),
`points` (false: the brain gets `/scan`; true: the cloud itself, cut to
`cloud_min_z` / `cloud_max_z`, -0.2 / 1.4, and finds people standing up in
it, as on CrowdBot's lidar; then add `--gate 0.5 --accel 0.3 --confirm 3`
to `brain_args` in a crowd),
`use_sim_time` (false). Run from the repository's root.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

HERE = os.path.dirname(os.path.abspath(__file__))
RUST_NODE = os.path.join(HERE, "..", "..", "ros2", "brain_node", "target", "release", "brain_node")


def generate_launch_description():
    arg = LaunchConfiguration
    sim_time = {"use_sim_time": arg("use_sim_time")}
    defaults = [
        ("node", RUST_NODE if os.path.exists(RUST_NODE) else "python"),
        ("brain", "target/release/examples/nav_brain"),
        ("brain_args", "--radius 0.35"),
        ("slam", "true"),
        ("slam_mode", "mapping"),
        ("map_file", ""),
        ("map", ""),
        ("cloud_topic", "utlidar/cloud"),
        ("state_topic", "sportmodestate"),
        ("min_height", "-0.2"),
        ("max_height", "0.5"),
        ("points", "false"),
        ("cloud_min_z", "-0.2"),
        ("cloud_max_z", "1.4"),
        ("use_sim_time", "false"),
    ]
    ros_args = lambda *params: [  # noqa: E731
        "--ros-args",
        *[x for k, v in params for x in ("-p", [k, ":=", v])],
    ]
    # slam_toolbox is a lifecycle node (Jazzy): configure it, then activate
    # it, as its own online_async_launch.py does.
    slam_node = LifecycleNode(
        package="slam_toolbox",
        # Mapping, or localising on a saved map.
        executable=PythonExpression(
            [
                "'localization_slam_toolbox_node' if '",
                arg("slam_mode"),
                "' == 'localization' else 'async_slam_toolbox_node'",
            ]
        ),
        name="slam_toolbox",
        namespace="",
        condition=IfCondition(arg("slam")),
        # With a map served, slam_toolbox's own map stays off `/map`.
        remappings=[
            ("map", PythonExpression(["'slam_map' if '", arg("map"), "' else 'map'"])),
            (
                "map_metadata",
                PythonExpression(["'slam_map_metadata' if '", arg("map"), "' else 'map_metadata'"]),
            ),
        ],
        parameters=[
            os.path.join(
                get_package_share_directory("slam_toolbox"),
                "config",
                "mapper_params_online_async.yaml",
            ),
            {
                "odom_frame": "odom",
                "map_frame": "map",
                "base_frame": "base_link",
                "scan_topic": "/scan",
                "mode": arg("slam_mode"),
                "map_file_name": arg("map_file"),
                "resolution": 0.05,
                "max_laser_range": 8.0,
                "map_update_interval": 1.0,
                "transform_publish_period": 0.05,
                "use_lifecycle_manager": False,
            },
            sim_time,
        ],
    )
    slam = [
        slam_node,
        EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(slam_node),
                transition_id=Transition.TRANSITION_CONFIGURE,
            ),
            condition=IfCondition(arg("slam")),
        ),
        RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=slam_node,
                start_state="configuring",
                goal_state="inactive",
                entities=[
                    EmitEvent(
                        event=ChangeState(
                            lifecycle_node_matcher=matches_action(slam_node),
                            transition_id=Transition.TRANSITION_ACTIVATE,
                        )
                    )
                ],
            ),
            condition=IfCondition(arg("slam")),
        ),
    ]
    served = PythonExpression(["'", arg("map"), "' != ''"])
    map_server = [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            condition=IfCondition(served),
            parameters=[{"yaml_filename": arg("map")}, sim_time],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map",
            condition=IfCondition(served),
            parameters=[{"autostart": True, "node_names": ["map_server"]}, sim_time],
        ),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults]
        + [
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                name="cloud_to_scan",
                remappings=[("cloud_in", arg("cloud_topic")), ("scan", "/scan")],
                parameters=[
                    {
                        "target_frame": "base_link",
                        "min_height": arg("min_height"),
                        "max_height": arg("max_height"),
                        "angle_min": -3.14159265,
                        "angle_max": 3.14159265,
                        "angle_increment": 0.01745329,
                        "range_min": 0.05,
                        "range_max": 8.0,
                        "use_inf": True,
                        "transform_tolerance": 0.05,
                    },
                    sim_time,
                ],
            ),
            *slam,
            *map_server,
            ExecuteProcess(
                cmd=[
                    sys.executable,
                    os.path.join(HERE, "go2_sport_bridge.py"),
                    *ros_args(
                        ("state_topic", arg("state_topic")),
                        ("use_sim_time", arg("use_sim_time")),
                    ),
                ],
                output="screen",
            ),
            ExecuteProcess(
                cmd=[
                    PythonExpression([f"'{sys.executable}' if '", arg("node"), "' == 'python' else '", arg("node"), "'"]),
                    PythonExpression([f"'{os.path.join(HERE, 'brain_node.py')}' if '", arg("node"), "' == 'python' else '--ros-args'"]),
                    *ros_args(
                        ("brain", arg("brain")),
                        ("brain_args", arg("brain_args")),
                        ("holonomic", "true"),
                        ("points", arg("points")),
                        ("cloud", arg("cloud_topic")),
                        ("cloud_min_z", arg("cloud_min_z")),
                        ("cloud_max_z", arg("cloud_max_z")),
                        ("use_sim_time", arg("use_sim_time")),
                    ),
                ],
                output="screen",
            ),
        ]
    )
