"""Nav2's TurtleBot3 Gazebo simulation, with `brain_node.py` in place of
Nav2's navigation.

The same world, robot, bridge and map as Nav2's
`tb3_simulation_launch.py headless:=True` (`nav2_bringup`), but instead of
Nav2's planner, controller, behaviours and BT navigator the brain serves
`navigate_to_pose` and the rest; the Rust
node reads the map's file itself. `map_server:=true` brings up Nav2's
map_server, as do AMCL and `brain_node.py`, which need it.

    ros2 launch scripts/ros2/tb3_brain.launch.py brain:=target/release/examples/nav_brain

The node is the Rust one, `ros2/brain_node`, where it has been built, else
`brain_node.py` (the same parameters, topics and actions); `node:=python`
runs the latter anyway.

The defaults (`BRAIN_ARGS`, `foresee:=true`, `max_speed:=0.46`,
`reverse:=true`, `imu:=true`) are the set that touched people least in
`results/tb3_people_compare.txt` (its last section), with the walking
people started at 16 different places. `foresee` follows the plan by
playing commands forward as the robot speeds up and turns, and 0.46 m/s is
as fast as this robot goes. Before, they were `foresee:=false
max_speed:=0.5` and, in `BRAIN_ARGS`, `--accel 0.3 --blind-speed 0.8
--blind-run 1.0 --blind-range 1.5` for `--accel 1 --turn-at-walls`; and
before that, `--radius 0.25 --speed 0.5 --cell 0.1 --gate 0.5 --accel 0.3 --confirm 3 --wall-margin 0.15`,
`reverse:=false` and `imu:=false`; `--wall-margin` was 0.15 until it
was found keeping wall returns as people beside the robot's way.

`collision_monitor:=true` puts Nav2's collision monitor between the brain
and the base, as Nav2's bringup has it. It is off by default: with the
brain it froze the robot for good, 0.13-0.2 m from a wall or pillar
(once anything is inside the footprint, its "approach" zone stops every
motion, backing away too), and in the walking people's way
(`results/tb3_people_compare.txt`).

`footprint:="[[x, y], ...]"` gives the brain Nav2's footprint for the
robot (in base_footprint) instead of a circle of `--radius`; see
`results/footprint.txt` for how a long load fared in this world.

`imu:=true` takes the robot's heading from its IMU: the bridge leaves out
the wheels' odom -> base_footprint transform, and the Rust node publishes
it instead, from the wheels' forward speed and the IMU's turn rate. With
`brain_node.py`, or `ekf:=true`, robot_localization's EKF does (as Nav2
setups commonly have it). Held by a person, the TB3's
wheels kept turning, and its wheel odometry's heading came round 180
degrees while the robot stood still.

The Rust node keeps the robot on the map itself, from every scan
(`localise`), and AMCL is not started: AMCL looks only once the wheels have
turned, and lost the robot when a person pushed it. `localise:=false`, or
`node:=python`, brings AMCL back.

`bare:=true` tells the Rust node the map's file and the robot's radius and
nothing else, not even that the time is simulated: it finds out the rest.
With it, TB3_STAMPED=1 has the robot take TwistStamped, and TB3_TOP=0.2
makes it drive no faster than that (m/s), neither of which it is told.

The robot is `tb3_robot.py`'s waffle: its IMU joined to the body (the
SDF leaves it lying loose), and Gazebo publishing where it really is.
"""

import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.actions import AppendEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode

HERE = os.path.dirname(os.path.abspath(__file__))
RUST_NODE = os.path.join(HERE, "..", "..", "ros2", "brain_node", "target", "release", "brain_node")
sys.path.insert(0, HERE)
import tb3_robot  # noqa: E402 (next to this file)
import tb3_scene  # noqa: E402

# The brain's defaults: a 0.22 m robot (Nav2's robot_radius for the
# waffle) that backs up as fast as it drives (reverse:=true), people who
# turn round 0.55 m before a wall they walk towards (as this world's do,
# within 5 cm; --blind-lanes has it learn where people walk, which that
# forecast uses), and no person tracked within 0.25 m of a wall (the
# walking people's centres come no nearer than 0.30 m; tracks 0.16-0.25 m
# from the walls are the walls), and people on the scan as 0.2 m circles
# fitted to their points and kept out of the beams that went by
# (--fit-gaps: half out from behind a pillar, they are where they are).
# A laser that meets shins is found out, and two legs are one person
# (--find-shins).
# Someone seen as one leg, then as two, is up to 0.8 m from where they were
# reckoned to be, and still the same person (--gate 0.8, 0.5 before).
# People come out from behind pillars a second
# before they are met: a track counts from its first sighting (--confirm 1)
# and trusts the fit to 3 cm (--det-sigma), and people may turn 0.3 m sooner
# or later than usual (--turn-spread; results/tb3_people_compare.txt). A plan
# may take 100 ms: with 200 the planner, quicker since, touched more people.
BRAIN_ARGS = ("--radius 0.22 --speed 0.5 --cell 0.1 --gate 0.8 --accel 1 --confirm 1 --wall-margin 0.25"
              " --plan-budget-ms 100 --expansions 400000 --sigma-growth 0.05 --response 0.3"
              " --limits 0.5,0,0.5,1.9 --turn-at-walls --horizon 20 --blind-lanes"
              " --fit-radius 0.2 --fit-gaps --find-shins --det-sigma 0.03 --turn-spread 0.3")

# Nav2's collision monitor as `nav2_params.yaml` has it for the TB3 (an
# "approach" zone: slow or stop 1.2 s before the footprint would meet a
# laser return), with the footprint given as a circle, since there is no
# local costmap to publish it. Nav2 publishes a 0.22 m circle (its
# robot_radius); 0.2 m is the waffle's own half-diagonal. A square of
# half-side 0.22 reaches 0.31 m at the corners and froze the robot
# turning in place 0.2 m from a wall.
MONITOR = """collision_monitor:
  ros__parameters:
    use_sim_time: true
    base_frame_id: base_footprint
    odom_frame_id: odom
    cmd_vel_in_topic: cmd_vel_smoothed
    cmd_vel_out_topic: cmd_vel
    state_topic: collision_monitor_state
    transform_tolerance: 0.2
    source_timeout: 1.0
    base_shift_correction: true
    stop_pub_timeout: 2.0
    polygons: [FootprintApproach]
    FootprintApproach:
      type: circle
      action_type: approach
      radius: 0.2
      time_before_collision: 1.2
      simulation_time_step: 0.1
      min_points: 6
      visualize: false
      enabled: true
    observation_sources: [scan]
    scan:
      type: scan
      topic: scan
      min_height: 0.15
      max_height: 2.0
      enabled: true
"""

# With imu:=true the Rust node itself joins the wheels' speed and the IMU's
# turn rate (`imu_topic`); for brain_node.py, or with ekf:=true, an EKF does.
IMU_ON = ["'", LaunchConfiguration("imu"), "'.lower() == 'true'"]
EKF_RUNS = [*IMU_ON, " and ('", LaunchConfiguration("node"), "' == 'python' or '", LaunchConfiguration("ekf"), "'.lower() == 'true')"]
# localise:=true (the default): the Rust node keeps the robot on the map, and AMCL is left out.
OWN_PLACE = ["'", LaunchConfiguration("localise"), "'.lower() == 'true' and '", LaunchConfiguration("node"), "' != 'python'"]
# ... and, with map_server:=false, reads the map's file itself, with no map_server.
OWN_MAP = [*OWN_PLACE, " and '", LaunchConfiguration("map_server"), "'.lower() != 'true'"]
MAP_SERVER = [*OWN_PLACE, " and '", LaunchConfiguration("map_server"), "'.lower() == 'true'"]
# robot_localization: odom -> base_footprint from the wheels' forward
# speed and the IMU's turn rate (2D).
EKF = """ekf_filter_node:
  ros__parameters:
    use_sim_time: true
    frequency: 30.0
    two_d_mode: true
    publish_tf: true
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom
    odom0: /odom
    odom0_config: [false, false, false, false, false, false, true, true, false, false, false, false, false, false, false]
    imu0: /imu
    imu0_config: [false, false, false, false, false, false, false, false, false, false, false, true, false, false, false]
"""


def imu_actions(sim, imu, robot_sdf):
    """The robot's spawn and bridge, as `spawn_tb3.launch.py` has them,
    less the wheels' transform; and the EKF that publishes it instead."""
    with open(os.path.join(sim, "configs", "turtlebot3_waffle_bridge.yaml")) as f:
        topics = [t for t in yaml.safe_load(f) if t["topic_name"] != "tf"]
    if os.environ.get("TB3_STAMPED") == "1":
        next(t for t in topics if t["topic_name"] == "cmd_vel")["ros_type_name"] = "geometry_msgs/msg/TwistStamped"
    bridge_yaml = tempfile.mktemp(prefix="tb3_bridge_", suffix=".yaml")
    with open(bridge_yaml, "w") as f:
        yaml.safe_dump(topics, f)
    ekf_yaml = tempfile.mktemp(prefix="tb3_ekf_", suffix=".yaml")
    with open(ekf_yaml, "w") as f:
        f.write(EKF)
    return [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(sim, "models"), condition=imu),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(sim), condition=imu),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge", output="screen", condition=imu,
            parameters=[{"config_file": bridge_yaml, "expand_gz_topic_names": True, "use_sim_time": True}],
        ),
        Node(
            package="ros_gz_sim", executable="create", output="screen", condition=imu,
            arguments=["-name", "turtlebot3_waffle", "-string", Command(["xacro namespace:= ", robot_sdf]),
                       "-x", "-2.00", "-y", "-0.50", "-z", "0.01", "-R", "0.00", "-P", "0.00", "-Y", "0.00"],
        ),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[ekf_yaml], condition=IfCondition(PythonExpression(EKF_RUNS))),
    ]


def generate_launch_description():
    bringup = get_package_share_directory("nav2_bringup")
    sim = get_package_share_directory("nav2_minimal_tb3_sim")
    world_sdf = tempfile.mktemp(prefix="nav2_", suffix=".sdf")
    with open(os.path.join(sim, "urdf", "turtlebot3_waffle.urdf")) as f:
        robot_description = f.read()
    arg = LaunchConfiguration
    monitor_yaml = tempfile.mktemp(prefix="tb3_monitor_", suffix=".yaml")
    with open(monitor_yaml, "w") as f:
        f.write(MONITOR)
    monitor = IfCondition(arg("collision_monitor"))
    imu = IfCondition(arg("imu"))
    robot_sdf = tb3_robot.robot_sdf()  # IMU joined; Gazebo's pose of it for scoring
    write_world = ExecuteProcess(cmd=["xacro", "-o", world_sdf, "headless:=True", os.path.join(sim, "worlds", "tb3_sandbox.sdf.xacro")])
    return LaunchDescription(
        [
            # The Rust node's executable, or "python": brain_node.py.
            DeclareLaunchArgument("node", default_value=RUST_NODE if os.path.exists(RUST_NODE) else "python"),
            DeclareLaunchArgument("brain", default_value="target/release/examples/nav_brain"),
            DeclareLaunchArgument("brain_args", default_value=BRAIN_ARGS),
            DeclareLaunchArgument("max_speed", default_value="0.46"),
            DeclareLaunchArgument("max_turn", default_value="1.9"),
            DeclareLaunchArgument("lookahead_s", default_value="0.8"),
            DeclareLaunchArgument("reverse", default_value="true"),
            DeclareLaunchArgument("foresee", default_value="true"),
            DeclareLaunchArgument("localise", default_value="true"),
            DeclareLaunchArgument("map_server", default_value="false"),
            DeclareLaunchArgument("bare", default_value="false"),
            DeclareLaunchArgument("relocalise", default_value="false"),
            DeclareLaunchArgument("slip_check", default_value="false"),
            DeclareLaunchArgument("verify_goal", default_value="false"),
            # As Nav2's TB3 bringup: Nav2's collision monitor between the
            # brain's velocity and the robot.
            DeclareLaunchArgument("collision_monitor", default_value="false"),
            DeclareLaunchArgument("imu", default_value="true"),
            DeclareLaunchArgument("ekf", default_value="false"),
            # map_server, AMCL and their manager in one process, as Nav2's own bringup has them.
            DeclareLaunchArgument("use_composition", default_value="True"),
            # Nav2's footprint, "[[x, y], ...]" (base_footprint): "" is round --radius.
            DeclareLaunchArgument("footprint", default_value=""),
            DeclareLaunchArgument("outline_guard", default_value="false"),
            DeclareLaunchArgument("goal_tolerance", default_value="0.25"),
            DeclareLaunchArgument("localisation_padding", default_value="0.0"),
            DeclareLaunchArgument("scan_match", default_value="false"),
            DeclareLaunchArgument("tight_follow", default_value="false"),
            Node(
                package="nav2_collision_monitor", executable="collision_monitor", output="screen",
                parameters=[monitor_yaml], condition=monitor,
            ),
            Node(
                package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_monitor",
                output="screen", condition=monitor,
                parameters=[{"use_sim_time": True, "autostart": True, "node_names": ["collision_monitor"]}],
            ),
            write_world,
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: os.path.exists(world_sdf) and os.remove(world_sdf))])),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(sim, "launch", "spawn_tb3.launch.py")),
                launch_arguments={"use_sim_time": "True", "robot_name": "turtlebot3_waffle",
                                  "robot_sdf": robot_sdf}.items(),
                condition=UnlessCondition(arg("imu")),
            ),
            *imu_actions(sim, imu, robot_sdf),
            # After the spawn include, which sets GZ_SIM_RESOURCE_PATH (as Nav2's).
            # Once its world is written: started together, it now and then found no file.
            RegisterEventHandler(OnProcessExit(target_action=write_world, on_exit=[
                ExecuteProcess(cmd=["gz", "sim", "-r", "-s", world_sdf], output="screen")])),
            Node(
                package="robot_state_publisher", executable="robot_state_publisher", output="screen",
                parameters=[{"use_sim_time": True, "robot_description": robot_description}],
            ),
            Node(
                package="rclcpp_components", executable="component_container_isolated", name="nav2_container", output="screen",
                parameters=[os.path.join(bringup, "params", "nav2_params.yaml"), {"use_sim_time": True, "autostart": True}],
                condition=IfCondition(PythonExpression(["('", arg("use_composition"), "'.lower() == 'true' and not (", *OWN_PLACE, ")) or (", *MAP_SERVER, ")"])),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "localization_launch.py")),
                # The sandbox's map, or a variant's with its walls (TB3_SCENE).
                launch_arguments={"map": tb3_scene.map_yaml(), "use_sim_time": "True",
                                  "use_composition": arg("use_composition"),
                                  "params_file": os.path.join(bringup, "params", "nav2_params.yaml")}.items(),
                condition=UnlessCondition(PythonExpression(OWN_PLACE)),
            ),
            # With localise:=true, of those the map_server at most.
            LoadComposableNodes(
                target_container="nav2_container", condition=IfCondition(PythonExpression(MAP_SERVER)),
                composable_node_descriptions=[
                    ComposableNode(package="nav2_map_server", plugin="nav2_map_server::MapServer", name="map_server",
                                   parameters=[{"use_sim_time": True, "yaml_filename": tb3_scene.map_yaml()}]),
                    ComposableNode(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
                                   name="lifecycle_manager_localization",
                                   parameters=[{"use_sim_time": True, "autostart": True, "node_names": ["map_server"]}]),
                ],
            ),
            ExecuteProcess(
                cmd=[arg("node"), "--ros-args", "-p", f"map:={tb3_scene.map_yaml()}", "-p", "radius:=0.22"],
                output="screen", condition=IfCondition(arg("bare")),
            ),
            ExecuteProcess(
                condition=UnlessCondition(arg("bare")),
                cmd=[
                    PythonExpression(["'/usr/bin/python3.12' if '", arg("node"), "' == 'python' else '", arg("node"), "'"]),
                    PythonExpression([f"'{os.path.join(HERE, 'brain_node.py')}' if '", arg("node"), "' == 'python' else '--ros-args'"]),
                    "--ros-args",
                    "-p", "use_sim_time:=true", "-p", ["brain:=", arg("brain")], "-p", ["brain_args:=", arg("brain_args")],
                    "-p", ["imu_topic:=", PythonExpression(["'\\'\\'' if ", *EKF_RUNS, " or not ", *IMU_ON, " else '/imu'"])],
                    "-p", "base_frame:=base_footprint", "-p", ["max_speed:=", arg("max_speed")],
                    "-p", ["max_turn:=", arg("max_turn")], "-p", ["lookahead_s:=", arg("lookahead_s")],
                    "-p", ["reverse:=", arg("reverse")], "-p", ["foresee:=", arg("foresee")],
                    "-p", ["footprint:='", arg("footprint"), "'"],
                    "-p", ["outline_guard:=", arg("outline_guard")],
                    "-p", ["goal_tolerance:=", arg("goal_tolerance")],
                    "-p", ["localisation_padding:=", arg("localisation_padding")],
                    "-p", ["scan_match:=", arg("scan_match")],
                    "-p", ["tight_follow:=", arg("tight_follow")],
                    "-p", ["map:=", PythonExpression([f"'{tb3_scene.map_yaml()}' if ", *OWN_MAP, " else \"''\""])],
                    "-p", ["localise:=", PythonExpression(["str(", *OWN_PLACE, ").lower()"])],
                    "-p", ["relocalise:=", arg("relocalise")], "-p", ["slip_check:=", arg("slip_check")], "-p", ["verify_goal:=", arg("verify_goal")],
                    "-p", ["cmd_vel_topic:=", PythonExpression(["'cmd_vel_smoothed' if '", arg("collision_monitor"), "'.lower() == 'true' else '/cmd_vel'"])],
                ],
                output="screen",
            ),
        ]
    )
