#!/usr/bin/env python3
"""Draw a `tb3_compare.py` run (`TB3_DUMP=1`) again in Gazebo, in 3D: the
TB3 world with the robot and the people put where the dump has them
(Gazebo's own poses), frame by frame, seen by a camera above the arena.

    python3.12 scripts/ros2/tb3_render3d.py RUN.jsonl FRAMES_DIR
        [--speed 6] [--fps 30] [--clock OTHER.jsonl]

Writes FRAMES_DIR/%05d.png and FRAMES_DIR/frames.json (per frame: the
run's time, the robot's pixel trail, whether it touches a person, the
leg, goals reached so far). `tb3_duel3d.py` puts two runs side by side.
The robot and the people are static models moved by `set_pose_vector`;
nothing is simulated. Needs ROS 2 Jazzy, `nav2_minimal_tb3_sim` and
Gazebo's Python bindings (gz.transport13, gz.msgs10).
"""

import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.image_pb2 import Image as ImageMsg  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402

from tb3_duel import CONTACT_M, Run  # noqa: E402

SIM = "/opt/ros/jazzy/share/nav2_minimal_tb3_sim"
CAM_W, CAM_H, HFOV = 960, 720, 0.9
# The camera: south of the arena, up and looking down at its middle.
CAM_POS = np.array([0.0, -2.6, 7.4])
CAM_PITCH, CAM_YAW = 1.22, math.pi / 2
TOPIC = "/tb3_render3d/camera"
PEOPLE_RGB = "0.15 0.35 0.85"


def model_sdf():
    """The waffle as a static model, without its sensors and plugins."""
    out = subprocess.run(["xacro", "namespace:=", os.path.join(SIM, "urdf", "gz_waffle.sdf.xacro")],
                         capture_output=True, text=True, check=True).stdout
    out = re.sub(r"<sensor .*?</sensor>", "", out, flags=re.S)
    out = re.sub(r"<plugin .*?</plugin>", "", out, flags=re.S)
    out = out.replace("package://", "file:///opt/ros/jazzy/share/")
    out = re.sub(r"<\?xml.*?\?>", "", out)
    out = re.sub(r"</?sdf[^>]*>", "", out)
    return out.replace("<model name=\"turtlebot3_waffle\">", "<model name=\"robot\"><static>true</static>", 1)


def extras():
    people = "".join(f"""<model name="person{k}"><static>true</static><pose>0 0 -5 0 0 0</pose>
<link name="body"><pose>0 0 0.85 0 0 0</pose><visual name="v"><geometry><cylinder><radius>0.2</radius>
<length>1.7</length></cylinder></geometry><transparency>0.3</transparency><material><ambient>{PEOPLE_RGB} 1</ambient><diffuse>{PEOPLE_RGB} 1</diffuse>
</material></visual></link></model>""" for k in range(3))
    goal = """<model name="goal"><static>true</static><pose>0 0 -5 0 0 0</pose><link name="l"><visual name="v">
<pose>0 0 0.01 0 0 0</pose><geometry><cylinder><radius>0.16</radius><length>0.02</length></cylinder></geometry>
<material><ambient>0.02 0.84 0.63 1</ambient><diffuse>0.02 0.84 0.63 1</diffuse><emissive>0.0 0.4 0.3 1</emissive>
</material></visual></link></model>"""
    halos = "".join(f"""<model name="halo_{name}"><static>true</static><pose>0 0 -5 0 0 0</pose><link name="l">
<visual name="v"><pose>0 0 0.006 0 0 0</pose><geometry><cylinder><radius>0.3</radius><length>0.012</length></cylinder>
</geometry><material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>
</visual></link></model>""" for name, rgb in (("ok", "0.95 0.45 0.0"), ("touch", "0.9 0.05 0.15")))
    cam = f"""<model name="camera"><static>true</static><pose>{CAM_POS[0]} {CAM_POS[1]} {CAM_POS[2]} 0 {CAM_PITCH} {CAM_YAW}</pose>
<link name="l"><sensor name="c" type="camera"><always_on>1</always_on><update_rate>30</update_rate><topic>{TOPIC}</topic>
<camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{CAM_W}</width><height>{CAM_H}</height>
<format>R8G8B8</format></image><clip><near>0.1</near><far>30</far></clip></camera></sensor></link></model>"""
    return people + goal + halos + cam + model_sdf()


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def project(x, y, z=0.0):
    """World point -> camera pixel (u, v), or None behind the camera."""
    d = np.array([x, y, z]) - CAM_POS
    # Camera axes: forward (x), left (y), up (z), from pitch then yaw.
    cp, sp, cy, sy = math.cos(CAM_PITCH), math.sin(CAM_PITCH), math.cos(CAM_YAW), math.sin(CAM_YAW)
    fwd = np.array([cp * cy, cp * sy, -sp])
    left = np.array([-sy, cy, 0.0])
    up = np.cross(fwd, left)
    xf, yl, zu = d @ fwd, d @ left, d @ up
    if xf <= 0.05:
        return None
    f = CAM_W / 2 / math.tan(HFOV / 2)
    return CAM_W / 2 - f * yl / xf, CAM_H / 2 - f * zu / xf


def pose(msg, name, x, y, z, yaw):
    p = msg.pose.add()
    p.name = name
    p.position.x, p.position.y, p.position.z = x, y, z
    w, qx, qy, qz = quat(0.0, 0.0, yaw)
    p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = w, qx, qy, qz


def main(argv):
    run_path, out_dir = argv[1], argv[2]
    speed = float(argv[argv.index("--speed") + 1]) if "--speed" in argv else 6.0
    fps = float(argv[argv.index("--fps") + 1]) if "--fps" in argv else 30.0
    other = argv[argv.index("--clock") + 1] if "--clock" in argv else None
    os.makedirs(out_dir, exist_ok=True)
    run = Run(run_path)
    end = run.ends[-1]
    if other:
        end = max(end, Run(other).ends[-1])
    end += 1.5
    world = subprocess.run(["xacro", "headless:=True", os.path.join(SIM, "worlds", "tb3_sandbox.sdf.xacro")],
                           capture_output=True, text=True, check=True).stdout
    world = world.replace("</world>", extras() + "</world>", 1)
    path = tempfile.mktemp(suffix=".sdf")
    with open(path, "w") as f:
        f.write(world)
    env = dict(os.environ)
    env["GZ_SIM_RESOURCE_PATH"] = ":".join([os.path.join(SIM, "models"), "/opt/ros/jazzy/share",
                                            env.get("GZ_SIM_RESOURCE_PATH", "")])
    gz = subprocess.Popen(["gz", "sim", "-r", "-s", path], env=env, start_new_session=True,
                          stdout=subprocess.DEVNULL, stderr=open(os.path.join(out_dir, "gz.log"), "w"))
    node = Node()
    latest = {"n": 0, "img": None}
    cond = threading.Condition()

    def on_image(msg):
        with cond:
            latest["n"] += 1
            latest["img"] = (msg.width, msg.height, bytes(msg.data))
            cond.notify_all()

    node.subscribe(ImageMsg, TOPIC, on_image)

    def grab(after):
        with cond:
            cond.wait_for(lambda: latest["n"] > after, timeout=30.0)
            if latest["n"] <= after:
                raise RuntimeError("no camera image")
            return latest["n"], latest["img"]

    try:
        grab(0)
        frames, trail = [], []
        n = int(end / speed * fps)
        for i in range(n):
            t = i * speed / fps
            done = t >= run.ends[-1]
            s = run.at(min(t, run.ends[-1]))
            x, y, yaw = s["real"]
            msg = Pose_V()
            pose(msg, "robot", x, y, 0.0, yaw)
            near = min(math.hypot(x - a, y - b) for a, b in s["truth"])
            touch = near < CONTACT_M and not done
            pose(msg, "halo_ok", x, y, -5.0 if touch else 0.0, 0.0)
            pose(msg, "halo_touch", x, y, 0.0 if touch else -5.0, 0.0)
            for k, (px, py) in enumerate(s["truth"]):
                pose(msg, f"person{k}", px, py, 0.0, 0.0)
            leg = run.leg(t)
            if leg is None:
                pose(msg, "goal", 0.0, 0.0, -5.0, 0.0)
            else:
                pose(msg, "goal", run.goals[leg][0], run.goals[leg][1], 0.0, 0.0)
            for _ in range(5):
                ok, _ = node.request("/world/default/set_pose_vector", msg, Pose_V, Boolean, 5000)
                if ok:
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError("set_pose_vector failed")
            # Two frames on, so the camera has drawn the new poses.
            k0 = latest["n"]
            grab(k0 + 1)
            _, (w, h, data) = grab(k0 + 2)
            Image.frombytes("RGB", (w, h), data).save(os.path.join(out_dir, f"{i:05d}.png"))
            if touch and leg is not None:
                run.touching.add(leg)
            if not done:
                uv = project(x, y)
                if uv:
                    trail.append([round(uv[0], 1), round(uv[1], 1)])
            reached = sum(r["result"] == "SUCCEEDED" and r["off_m"] <= 0.5
                          for r, e in zip(run.rows, run.ends) if t >= e)
            ring = [project(x + CONTACT_M * math.cos(a), y + CONTACT_M * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 33)]
            frames.append({"t": round(min(t, run.ends[-1]), 2), "done": done, "touch": touch,
                           "touching": len(run.touching), "reached": reached, "trail": trail[-300:],
                           "ring": [list(p) for p in ring if p] if touch else []})
            if i % 50 == 0:
                print(f"{i}/{n}", flush=True)
        with open(os.path.join(out_dir, "frames.json"), "w") as f:
            json.dump(frames, f)
    finally:
        os.killpg(gz.pid, 15)
        try:
            gz.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(gz.pid, 9)
        os.remove(path)
        time.sleep(0.5)


if __name__ == "__main__":
    main(sys.argv)
