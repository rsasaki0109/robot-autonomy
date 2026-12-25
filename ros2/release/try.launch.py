"""Try the node without a robot: Nav2's TurtleBot3 in Gazebo, RViz, and this
node told the map and the robot's radius, nothing else.

    ros2 launch ./try.launch.py                  # people:=true: three walk about
                                                 # rviz:=false: without a screen

Set a goal in RViz (`Nav2 Goal`): it finds out where it is as it drives. Or

    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
        "{header: {frame_id: map}, pose: {position: {x: 1.8, y: 0.5}, orientation: {w: 1.0}}}"
"""

import os
import shutil
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    rviz = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "rviz_launch.py")
    people = IfCondition(LaunchConfiguration("people"))
    return LaunchDescription([
        DeclareLaunchArgument("people", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(HERE, "sim", "tb3_brain.launch.py")),
            launch_arguments={"bare": "true", "node": os.path.join(HERE, "brain_node")}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rviz), launch_arguments={"use_sim_time": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        # Put in once Gazebo is up; they stand until told to walk.
        TimerAction(period=8.0, condition=people, actions=[ExecuteProcess(
            cmd=[sys.executable, os.path.join(HERE, "sim", "tb3_people.py"), "--ros-args", "-p", "use_sim_time:=true"], output="screen")]),
        TimerAction(period=16.0, condition=people, actions=[ExecuteProcess(
            cmd=[sys.executable, shutil.which("ros2"), "topic", "pub", "--once", "/people_start", "std_msgs/msg/Empty"], output="log")]),
    ])
