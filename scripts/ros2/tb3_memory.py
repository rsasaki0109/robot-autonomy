#!/usr/bin/env python3
"""How much memory Nav2 and the brain take, on the same drive.

Starts `tb3_compare.py` (Nav2's TurtleBot3 Gazebo simulation, the same
goals) and reads, twice a second, what each navigation process holds. The
simulator, its bridge, the robot's own state publisher and the script that
sends the goals are left out; map_server and AMCL, which both sides run, are
counted apart.

    python3.12 scripts/ros2/tb3_memory.py nav2 OUT.jsonl [tb3_compare arguments]
    python3.12 scripts/ros2/tb3_memory.py brain OUT.jsonl [tb3_compare arguments]

`use_composition:=False` runs Nav2 as separate processes (its simulation's
default is one). `TB3_MAP_M=100` in the environment puts the same drive on
a 100 m x 100 m map.

`own` is what goes away when the process does (USS: its private pages);
`pss` adds its share of the libraries other processes use too; `rss` counts
those in full, for every process again. Peaks are the most seen at once.
"""

import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
# What a process is, by the words of its command line, the first that fits.
NAVIGATION = ["component_container", "controller_server", "planner_server", "smoother_server", "behavior_server",
              "bt_navigator", "waypoint_follower", "velocity_smoother", "collision_monitor", "route_server",
              "opennav_docking", "docking_server", "brain_node.py", "nav_brain", "ekf_node"]
LOCALISATION = ["map_server", "amcl"]
MANAGER = "lifecycle_manager"


def kind(argv):
    """(group, name) of a process of either navigator, or None."""
    names = [os.path.basename(a) for a in argv[:2]]
    for n in names:
        for w in LOCALISATION:
            if n == w:
                return "localisation", w
        if n == MANAGER:
            return ("localisation" if any("localization" in a for a in argv) else "navigation"), MANAGER
        for w in NAVIGATION:
            if n.startswith(w):
                return "navigation", w
    return None


def memory(pid):
    """(own, pss, rss) of a process, MB."""
    f = dict.fromkeys(("Private_Clean", "Private_Dirty", "Pss", "Rss"), 0)
    for line in open(f"/proc/{pid}/smaps_rollup"):
        k, _, v = line.partition(":")
        if k in f:
            f[k] = int(v.split()[0])
    return [(f["Private_Clean"] + f["Private_Dirty"]) / 1024, f["Pss"] / 1024, f["Rss"] / 1024]


def sample():
    seen = {}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            argv = open(f"/proc/{pid}/cmdline").read().split("\0")
            k = kind(argv)
            if k:
                m = memory(pid)
                old = seen.get("/".join(k), [0, 0, 0])
                seen["/".join(k)] = [a + b for a, b in zip(old, m)]
        except (OSError, ProcessLookupError):
            continue
    return seen


def main():
    mode, out = sys.argv[1], sys.argv[2]
    run = subprocess.Popen([sys.executable, os.path.join(HERE, "tb3_compare.py"), mode, out, *sys.argv[3:]],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rows, start = [], time.time()
    with open(out + ".memory", "w") as f:
        while run.poll() is None:
            s = sample()
            rows.append(s)
            f.write(json.dumps({"t": round(time.time() - start, 1), "mb": {k: [round(x, 1) for x in v] for k, v in s.items()}}) + "\n")
            time.sleep(0.5)
    print(f"{mode}: {len(rows)} readings, exit {run.returncode}")
    print(f"{'peak, MB':44}{'own':>8}{'pss':>8}{'rss':>8}")
    for k in sorted({k for r in rows for k in r}):
        print(f"  {k:42}" + "".join(f"{max(r[k][i] for r in rows if k in r):8.1f}" for i in range(3)))
    for g in ("navigation", "localisation", ""):
        t = [[sum(v[i] for k, v in r.items() if k.startswith(g)) for i in range(3)] for r in rows if r]
        if t:
            print(f"  {'ALL ' + (g or 'together'):42}" + "".join(f"{max(x[i] for x in t):8.1f}" for i in range(3)))


if __name__ == "__main__":
    main()
