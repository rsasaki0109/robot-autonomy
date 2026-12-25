Robot navigation for ROS 2 Jazzy, in Nav2's place, with nothing to build. Told the map and the robot's size, it finds out the rest.

| computer | file |
|---|---|
| PC (x86_64) | `brain_node-jazzy-x86_64.tar.gz` |
| 64-bit ARM (a Raspberry Pi 5, for one) | `brain_node-jazzy-aarch64.tar.gz` |

It needs Ubuntu 24.04 with ROS 2 Jazzy.

```bash
sudo apt install ros-jazzy-nav2-msgs ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim
```

```bash
curl -L https://github.com/rsasaki0109/robot-autonomy/releases/latest/download/brain_node-jazzy-$(uname -m).tar.gz | tar xz
```

```bash
source /opt/ros/jazzy/setup.bash && ros2 launch ./brain_node-jazzy-$(uname -m)/try.launch.py people:=true
```

That is a TurtleBot3 in Gazebo, nobody having told it where it stands, so RViz shows the map without it at first. Give it a goal (`Nav2 Goal`, drag on the map): it finds its place as it drives. On a robot of your own (the last two packages are then not needed):

```bash
./brain_node-jazzy-$(uname -m)/brain_node --ros-args -p map:=/path/to/map.yaml -p radius:=0.22
```

**Before a real robot:** this has driven robots in simulation only, none in the world yet, and it is not a safety system. Start slow (`-p max_speed:=0.2`), with room round it and a hand on the stop button. It drives a differential drive with a 2D laser.

What it does better than Nav2, and what not: https://rsasaki0109.github.io/robot-navigation/
