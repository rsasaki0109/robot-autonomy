#!/bin/bash
# Puts the built node, all it needs beside ROS 2, into one archive:
#   ros2/release/pack.sh BRAIN_NODE NAV_BRAIN OUT_FOLDER
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd) root=$(cd "$(dirname "$0")/../.." && pwd)
name=brain_node-jazzy-$(uname -m)
to=$(mktemp -d)/$name
mkdir -p "$to/sim" "$3"
install -m 755 -s "$1" "$to/brain_node"
install -m 755 -s "$2" "$to/nav_brain"
cp "$here/README.txt" "$here/try.launch.py" "$root"/LICENSE-* "$to/"
cp "$root"/scripts/ros2/{tb3_brain.launch,tb3_robot,tb3_scene,tb3_people}.py "$to/sim/"
python3 "$here/third_party.py" > "$to/THIRD_PARTY.txt"
tar -C "$(dirname "$to")" --owner=0 --group=0 -czf "$3/$name.tar.gz" "$name"
echo "$3/$name.tar.gz"
