brain_node: robot navigation for ROS 2 Jazzy, in Nav2's place
=============================================================

Told the map and the robot's size, it finds the rest out: topics, frames,
clock, where the robot is. It tells people from walls and plans around where
they will be. Nothing to build.

Needs: Ubuntu 24.04 with ROS 2 Jazzy, a differential drive with a 2D laser,
odometry, and where the laser sits on TF (robot_state_publisher has that).

    sudo apt install ros-jazzy-nav2-msgs
    source /opt/ros/jazzy/setup.bash

On your robot (radius in metres; or footprint:="[[x, y], ...]"):

    ./brain_node --ros-args -p map:=/path/to/map.yaml -p radius:=0.22

The map is one that Nav2 takes: a YAML file and a PGM picture. The node says
what it found and what is missing. Then give it a goal in RViz, or:

    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
        "{header: {frame_id: map}, pose: {position: {x: 1.8, y: 0.5}, orientation: {w: 1.0}}}"

Or as to Nav2: its NavigateToPose action, BasicNavigator, a behaviour tree.

Without a robot, a TurtleBot3 in Gazebo (Nav2's own simulation):

    sudo apt install ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim
    ros2 launch ./try.launch.py              # people:=true: three walk about

Nobody has told it where it stands, so RViz shows the map without it at
first. Give it a goal (Nav2 Goal, drag on the map): it finds its place as it
drives.

BEFORE A REAL ROBOT: this has driven robots in simulation only, none in the
world yet. It is not a safety system. Start slow (-p max_speed:=0.2), with
room round it and a hand on the stop button.

Keep brain_node and nav_brain in one folder: the first starts the second.
More, and what it cannot do: https://github.com/rsasaki0109/robot-autonomy
MIT or Apache-2.0, at your choice; THIRD_PARTY.txt has the licences of the
libraries inside.
