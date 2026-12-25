#!/usr/bin/env python3
"""Set down anywhere on a map and told nothing: who knows where they are?

The Rust brain_node (`locate`), or Nav2's AMCL after its own global
localisation service (`/reinitialize_global_localization`: particles all over
the map), Nav2's default parameters. No simulator: a robot moved here, its
laser cast through the map's cells (1 cm of noise, a beam in 100 lost), its
wheels 2 % out. Both see the same: it stands 3 s, turns once round, then
drives about (on where there is room, else round) for 10 m. With --carry it is
then picked up and set down elsewhere, and does the same again.

    source /opt/ros/jazzy/setup.bash
    ROS_DOMAIN_ID=51 python3.12 scripts/ros2/locate_compare.py brain MAP.yaml OUT.jsonl \
        [--reach 3.5] [--tries 40] [--first 0] [--people 0] [--particles 2000] [--carry]
        [--record DIR]   # every step of each try, for scripts/locate_video.py
    python3.12 scripts/ros2/locate_compare.py --report OUT.jsonl...

One JSON line a try: at each stage how far off the place is that TF gives
(null: none given), and how sure /amcl_pose says it is (standard deviation, m).
"""

import argparse
import json
import math
import os
import subprocess
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.environ.get("BRAIN_NODE") or os.path.join(HERE, "../../ros2/brain_node/target/release/brain_node")
PARAMS = "/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml"
STAGES = ("stood", "turned", "driven 2 m", "driven 5 m", "driven 10 m")
AFTER = tuple(f"carried off, {s}" for s in STAGES)
STEP = 0.05  # s of its time
SPEED = float(os.environ.get("SPEED", 1))  # times real time; faster, AMCL with many particles falls behind


def compose(a, b):
    s, c = math.sin(a[2]), math.cos(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class World:
    def __init__(self, path):
        import yaml
        from PIL import Image

        y = yaml.safe_load(open(path))
        image = np.asarray(Image.open(os.path.join(os.path.dirname(path), y["image"])).convert("L"))[::-1] / 255.0
        dark = image if y["negate"] else 1 - image
        self.wall, self.free = dark > y["occupied_thresh"], dark < y["free_thresh"]
        self.res, self.origin = y["resolution"], y["origin"]

    def at(self, grid, x, y, off):
        i = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        h, w = grid.shape
        on = (i >= 0) & (j >= 0) & (i < w) & (j < h)
        return np.where(on, grid[np.clip(j, 0, h - 1), np.clip(i, 0, w - 1)], off)

    def clear(self, x, y, r):
        d = np.arange(-r, r + 1e-6, self.res)
        return bool(self.at(self.free, x + d[:, None], y + d[None, :], False).all())

    def scan(self, pose, reach, people, rng):
        a = pose[2] + np.radians(np.arange(360))
        r = np.arange(0.0, reach, 0.02)
        hit = self.at(self.wall, pose[0] + np.cos(a)[:, None] * r, pose[1] + np.sin(a)[:, None] * r, False)
        out = np.where(hit.any(1), r[hit.argmax(1)], np.inf)
        for px, py in people:
            dx, dy = px - pose[0], py - pose[1]
            on, off = dx * np.cos(a) + dy * np.sin(a), dx * np.sin(a) - dy * np.cos(a)
            seen = (on > 0) & (np.abs(off) < 0.2)
            out[seen] = np.minimum(out[seen], on[seen] - np.sqrt(0.04 - off[seen] ** 2))
        out = out + rng.normal(0, 0.01, 360)
        out[(rng.random(360) < 0.01) | (out > reach)] = np.inf
        return out


def anywhere(world, rng):
    while True:
        h, w = world.wall.shape
        x = world.origin[0] + rng.random() * w * world.res
        y = world.origin[1] + rng.random() * h * world.res
        if world.clear(x, y, 0.3):
            return x, y, wrap(rng.random() * math.tau)


def drive(world, rng, start, stages):
    """Its moves from `start` (ahead m, turn rad) with the stage each ends."""
    at = start
    moves = [(0.0, 0.0, None)] * int(3 / STEP) + [(0.0, 0.0, stages[0])]
    n = int(math.tau / 0.5 / STEP)
    moves += [(0.0, math.tau / n, None)] * n + [(0.0, 0.0, stages[1])]
    gone, turning, marks = 0.0, 0.0, [2.0, 5.0, 10.0]
    while marks and len(moves) < 200 / STEP:
        ahead = compose(at, (0.35, 0.0, 0.0))
        if turning == 0.0 and world.clear(ahead[0], ahead[1], 0.2):
            move = (0.22 * STEP, 0.3 * STEP * (rng.random() - 0.5))
        else:
            turning = turning or rng.choice((-1, 1)) * 0.6 * STEP
            move = (0.0, turning)
            if rng.random() < 0.03:
                turning = 0.0
        at = compose(at, (move[0], 0.0, move[1]))
        gone += move[0]
        mark = None
        if gone >= marks[0]:
            mark = stages[5 - len(marks)]
            marks.pop(0)
        moves.append((*move, mark))
    return moves


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("who", choices=("brain", "amcl"))
    p.add_argument("map")
    p.add_argument("out")
    p.add_argument("--reach", type=float, default=3.5)
    p.add_argument("--tries", type=int, default=40)
    p.add_argument("--first", type=int, default=0)
    p.add_argument("--people", type=int, default=0)
    p.add_argument("--carry", action="store_true", help="then carried elsewhere, and the same again")
    p.add_argument("--particles", type=int, default=2000)
    p.add_argument("--record", help="directory for every step of each try: where it is, where it is said to be, the scans")
    a = p.parse_args()

    import rclpy
    import yaml
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from std_srvs.srv import Empty
    from tf2_msgs.msg import TFMessage

    world = World(a.map)
    rclpy.init()
    node = rclpy.create_node("locate_compare")
    clock, scans = node.create_publisher(Clock, "/clock", 10), node.create_publisher(LaserScan, "/scan", 5)
    tf = node.create_publisher(TFMessage, "/tf", 100)
    fixed = node.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    told, sure = {}, {}

    def on_tf(m):
        for t in m.transforms:
            if t.header.frame_id == "map" and t.child_frame_id == "odom":
                q = t.transform.rotation
                told["at"] = (t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w))

    def on_pose(m):
        sure["m"] = math.sqrt(max(m.pose.covariance[0], m.pose.covariance[7], 0.0))

    node.create_subscription(TFMessage, "/tf", on_tf, 100)
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_pose,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    cloud = {}
    if a.record and a.who == "amcl":
        from nav2_msgs.msg import ParticleCloud
        from rclpy.qos import qos_profile_sensor_data

        def on_cloud(m):
            q = m.particles[:: max(len(m.particles) // 500, 1)]
            cloud["at"] = [(round(x.pose.position.x, 2), round(x.pose.position.y, 2)) for x in q]

        node.create_subscription(ParticleCloud, "/particle_cloud", on_cloud, qos_profile_sensor_data)

    def transform(parent, child, at, stamp):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
        t.transform.translation.x, t.transform.translation.y = float(at[0]), float(at[1])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(at[2] / 2), math.cos(at[2] / 2)
        return t

    def ros_time(t):
        return rclpy.time.Time(nanoseconds=int(t * 1e9)).to_msg()

    tmp = tempfile.mkdtemp()
    log = open(os.path.join(tmp, "log"), "w")

    def start(cmd):
        return subprocess.Popen(cmd, stdout=log, stderr=log)

    def call(kind, name, request):
        client = node.create_client(kind, name)
        if not client.wait_for_service(timeout_sec=20):
            raise RuntimeError(f"no {name}; {log.name}")
        done = client.call_async(request)
        rclpy.spin_until_future_complete(node, done, timeout_sec=20)
        node.destroy_client(client)
        return done.result()

    now = 10.0
    procs = []

    def begin():
        """Whoever is asked, knowing nothing."""
        if a.who == "brain":
            sim = ["-p", "use_sim_time:=true", "-p", f"map:={a.map}"]
            brain = ["-p", "brain:=/bin/cat", "-p", "localise:=true", "-p", "base_frame:=base_footprint"]
            procs.append(start([NODE, "--ros-args", *sim, *brain]))
            # It hears the laser and the wheels before the clock runs on.
            while scans.get_subscription_count() == 0 or tf.get_subscription_count() < 2:
                time.sleep(0.05)
            time.sleep(1.0)
            return
        if not procs:
            params = yaml.safe_load(open(PARAMS))["amcl"]["ros__parameters"]
            params.update(max_particles=a.particles, use_sim_time=True)
            path = os.path.join(tmp, "amcl.yaml")
            yaml.safe_dump({"amcl": {"ros__parameters": params}}, open(path, "w"))
            lib = "/opt/ros/jazzy/lib"
            procs.append(start([f"{lib}/nav2_map_server/map_server", "--ros-args", "-p", f"yaml_filename:={a.map}"]))
            procs.append(start([f"{lib}/nav2_amcl/amcl", "--ros-args", "--params-file", path]))
            for name in ("map_server", "amcl"):
                for change in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                    call(ChangeState, f"/{name}/change_state", ChangeState.Request(transition=Transition(id=change)))
            time.sleep(1.0)
        call(Empty, "/reinitialize_global_localization", Empty.Request())

    out = open(a.out, "a")
    try:
        for seed in range(a.first, a.first + a.tries):
            rng = np.random.default_rng(seed)
            at = anywhere(world, rng)
            moves = drive(world, rng, at, STAGES)
            if a.carry:  # picked up, and set down anywhere: the wheels feel nothing
                to = anywhere(world, rng)
                moves += [(None, to, None), *drive(world, rng, to, AFTER)]
            people = [compose(at, (r * math.cos(b), r * math.sin(b), 0.0))[:2]
                      for r, b in zip(0.6 + 3 * rng.random(a.people), math.tau * rng.random(a.people))]
            fixed.publish(TFMessage(transforms=[transform("base_footprint", "base_link", (0, 0, 0), ros_time(now)),
                                                transform("base_footprint", "base_scan", (0, 0, 0), ros_time(now))]))
            odom = (0.0, 0.0, 0.0)
            begin()
            told.clear()
            sure.clear()
            row = dict(who=a.who, map=os.path.basename(a.map), reach=a.reach, people=a.people, seed=seed, stages={})
            if a.who == "amcl":
                row["particles"] = a.particles
            cloud.clear()
            steps = []
            due, first, began = time.monotonic(), None, now
            for k, (on, turn, mark) in enumerate(moves):
                now += STEP
                if on is None:
                    at, on, turn = turn, 0.0, 0.0
                at = compose(at, (on, 0.0, turn))
                odom = compose(odom, (1.02 * on, 0.0, 1.02 * turn))
                step = dict(t=round(now - began, 2), at=[round(float(v), 3) for v in at])
                stamp = ros_time(now)
                clock.publish(Clock(clock=stamp))
                tf.publish(TFMessage(transforms=[transform("odom", "base_footprint", odom, stamp)]))
                if k % 4 == 0:
                    m = LaserScan(angle_min=0.0, angle_max=math.radians(359), angle_increment=math.radians(1),
                                  range_min=0.1, range_max=a.reach)
                    m.header.frame_id, m.header.stamp = "base_scan", stamp
                    m.ranges = world.scan(at, a.reach, people, rng).astype(np.float32).tolist()
                    scans.publish(m)
                    step["scan"] = [round(v, 2) if v < a.reach else None for v in m.ranges]
                due += STEP / SPEED
                while True:
                    left = due - time.monotonic()
                    rclpy.spin_once(node, timeout_sec=max(left, 0.0))
                    if left <= 0:
                        break
                off = None
                if "at" in told:
                    p = compose(told["at"], odom)
                    off = [round(math.hypot(p[0] - at[0], p[1] - at[1]), 3), round(abs(wrap(p[2] - at[2])), 3)]
                    if first is None and off[0] < 0.5 and off[1] < 0.35:
                        first = round(now - began, 2)
                    step["said"] = [round(float(v), 3) for v in p]
                if "at" in cloud:
                    step["cloud"] = cloud.pop("at")
                steps.append(step)
                if mark:
                    step["stage"] = mark
                    row["stages"][mark] = dict(off=off, sure=sure.get("m"))
            row["first_right_s"] = first
            if a.record:
                os.makedirs(a.record, exist_ok=True)
                name = f"{a.who}_{os.path.basename(a.map)[:-5]}_{seed}.json"
                json.dump(dict(row, steps=steps), open(os.path.join(a.record, name), "w"))
            out.write(json.dumps(row) + "\n")
            out.flush()
            if a.who == "brain":
                procs[-1].terminate()
                procs.pop().wait(10)
            time.sleep(0.2)
    finally:
        for q in procs:
            q.terminate()
        node.destroy_node()
        rclpy.shutdown()


def right(s):
    return s["off"] is not None and s["off"][0] < 0.5 and s["off"][1] < 0.35


def report(paths):
    rows = [json.loads(line) for path in paths for line in open(path)]
    keys = sorted({(r["map"], r["reach"], r["people"], r["who"], r.get("particles", 0)) for r in rows})
    print("right (within 0.5 m and 20 deg) / wrong / no place given, of the tries; wrong but sure: with a sigma < 0.3 m on /amcl_pose\n")
    for key in keys:
        some = [r for r in rows if (r["map"], r["reach"], r["people"], r["who"], r.get("particles", 0)) == key]
        name, reach, people, who, particles = key
        print(f"{name}, laser {reach} m, {people} people unknown to the map: {who}{f' ({particles} particles)' if particles else ''}, {len(some)} tries")
        for stage in STAGES + AFTER:
            s = [r["stages"][stage] for r in some if stage in r["stages"]]
            if not s:
                continue
            good, none = sum(map(right, s)), sum(x["off"] is None for x in s)
            sure = sum(not right(x) and x["off"] is not None and (x["sure"] or 9) < 0.3 for x in s)
            print(f"  {stage:24} {good:3} / {len(s) - good - none:3} / {none:3}   wrong but sure {sure}")


if __name__ == "__main__":
    import sys

    if sys.argv[1:2] == ["--report"]:
        report(sys.argv[2:])
    else:
        main()
