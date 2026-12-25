#!/usr/bin/env python3
"""Hold the maps the Rust node reads itself (`map:=FILE.yaml`) against those
of Nav2's own map_server: the maps nav2_bringup ships (if it is installed),
and one of them and all 256 shades in every mode, negated and turned; every
cell and the metadata.

    source /opt/ros/jazzy/setup.bash
    python3.12 scripts/ros2/map_file_check.py ros2/brain_node/target/release/brain_node
"""

import glob
import os
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
import yaml
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile

MAPS = "/opt/ros/jazzy/share/nav2_bringup/maps"
MAP_SERVER = "/opt/ros/jazzy/lib/nav2_map_server/map_server"


def cases(tmp):
    for path in sorted(glob.glob(f"{MAPS}/*.yaml")):
        yield os.path.basename(path), path
    # Every shade there is, too, and the map of Nav2's TB3 world.
    with open(f"{tmp}/shades.pgm", "wb") as f:
        f.write(b"P5\n16 16\n255\n" + bytes(range(256)))
    base = {"resolution": 0.05, "origin": [-3.5, 2.0, 0.4], "occupied_thresh": 0.65, "free_thresh": 0.196}
    for image in filter(os.path.exists, (f"{MAPS}/tb3_sandbox.pgm", f"{tmp}/shades.pgm")):
        for mode in ("trinary", "scale", "raw"):
            for negate in (0, 1):
                name = f"{os.path.basename(image)[:-4]}_{mode}_{negate}"
                path = f"{tmp}/{name}.yaml"
                with open(path, "w") as f:
                    yaml.safe_dump(dict(base, image=image, mode=mode, negate=negate), f)
                yield name, path


def start(node, server):
    """Configure and activate a lifecycle node."""
    client = node.create_client(ChangeState, f"{server}/change_state")
    if not client.wait_for_service(timeout_sec=20.0):
        raise RuntimeError(f"{server} did not start")
    for change in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        asked = client.call_async(ChangeState.Request(transition=Transition(id=change)))
        rclpy.spin_until_future_complete(node, asked, timeout_sec=20.0)
        if not (asked.done() and asked.result().success):
            raise RuntimeError(f"{server}: transition {change} failed")
    node.destroy_client(client)


def heard(node, topic, timeout=20.0):
    """The first map on `topic`."""
    got = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(OccupancyGrid, topic, got.append, qos)
    end = time.time() + timeout
    while not got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return got[0] if got else None


def main():
    ours = os.path.abspath(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node("map_file_check")
    bad = 0
    with tempfile.TemporaryDirectory() as tmp:
        for name, path in cases(tmp):
            server = subprocess.Popen([MAP_SERVER, "--ros-args", "-r", "__node:=nav2_map_server", "-p", f"yaml_filename:={path}",
                                       "-p", "topic_name:=/nav2_map"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            brain = subprocess.Popen([ours, "--ros-args", "-p", "brain:=/bin/cat", "-p", f"map:={path}"],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                start(node, "/nav2_map_server")
                a, b = heard(node, "/nav2_map"), heard(node, "/map")
            finally:
                for p in (server, brain):
                    p.terminate()
                    p.wait(10)
            if a is None or b is None:
                print(f"FAIL  {name}: no map from {'Nav2' if a is None else 'the node'}", flush=True)
                bad += 1
                continue
            x, y = np.array(a.data), np.array(b.data)
            a.info.map_load_time = b.info.map_load_time
            q, r = a.info.origin.orientation, b.info.origin.orientation
            same_turn = abs(q.z - r.z) + abs(q.w - r.w) < 1e-9
            a.info.origin.orientation = r
            same = same_turn and a.info == b.info and a.header.frame_id == b.header.frame_id
            off = int((x != y).sum()) if x.shape == y.shape else -1
            ok = same and off == 0
            bad += not ok
            values = len(np.unique(x))
            print(f"{'PASS' if ok else 'FAIL'}  {name}: {a.info.width} x {a.info.height}, {values} values, "
                  f"{off} cells differ{'' if same else ', metadata differs'}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(bad > 0)


if __name__ == "__main__":
    main()
