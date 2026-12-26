#!/usr/bin/env python3
"""How much memory and processor time Nav2 and the brain take, on the same drive.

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
`cpu` is the processor time used while driving, from the first goal's end to
the last one's, in % of one core. Every reading is kept in OUT.jsonl.memory,
and with TB3_TRACE=1 the robot's way in OUT.jsonl.trace; the two are what
`scripts/memory_video.py` draws.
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
              "opennav_docking", "docking_server", "brain_node", "nav_brain", "ekf_node"]
LOCALISATION = ["map_server", "amcl"]
MANAGER = "lifecycle_manager"


def kind(argv, mode):
    """(group, name) of a process of either navigator, or None."""
    names = [os.path.basename(a) for a in argv[:2]]
    for n in names:
        for w in LOCALISATION:
            if n == w:
                return "localisation", w
        if n == MANAGER:
            return ("localisation" if any("localization" in a for a in argv) else "navigation"), MANAGER
        if mode == "brain" and n.startswith("component_container"):
            return "localisation", "container (map_server, amcl, manager)"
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


def cpu(pid):
    """Processor time a process has used, s."""
    f = open(f"/proc/{pid}/stat").read().rpartition(")")[2].split()
    return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")


def driving(ticks):
    """{process: % of one core} from the first goal's end to the last one's.
    `ticks`: (time, goals done, {(process, pid): s}) per reading."""
    done = max((n for _, n, _ in ticks), default=0)
    if done < 2:
        return {}
    a = next(t for t in ticks if t[1] >= 1)
    b = next(t for t in ticks if t[1] == done)
    last, used = {}, {}
    for t in ticks:  # as last seen: it may have ended with the last goal
        if a[0] <= t[0] <= b[0]:
            last.update(t[2])
    for (k, pid), s in last.items():
        used[k] = used.get(k, 0.0) + s - a[2].get((k, pid), 0.0)
    return {k: 100 * s / (b[0] - a[0]) for k, s in used.items()}


def goals_done(out):
    try:
        return sum(1 for _ in open(out))
    except OSError:
        return 0


def sample(mode):
    seen, used = {}, {}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            argv = open(f"/proc/{pid}/cmdline").read().split("\0")
            k = kind(argv, mode)
            if k:
                m = memory(pid)
                old = seen.get("/".join(k), [0, 0, 0])
                seen["/".join(k)] = [a + b for a, b in zip(old, m)]
                used["/".join(k), pid] = cpu(pid)
        except (OSError, ProcessLookupError):
            continue
    return seen, used


def main():
    mode, out = sys.argv[1], sys.argv[2]
    if os.path.exists(out):
        os.remove(out)
    run = subprocess.Popen([sys.executable, os.path.join(HERE, "tb3_compare.py"), mode, out, *sys.argv[3:]],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rows, ticks, start = [], [], time.time()
    with open(out + ".memory", "w") as f:
        while run.poll() is None:
            s, used = sample(mode)
            rows.append(s)
            ticks.append((time.time(), goals_done(out), used))
            f.write(json.dumps({"t": round(time.time() - start, 1), "at": round(ticks[-1][0], 2),
                                "cpu_s": {f"{k} {pid}": round(v, 2) for (k, pid), v in used.items()},
                                "mb": {k: [round(x, 1) for x in v] for k, v in s.items()}}) + "\n")
            time.sleep(0.5)
    print(f"{mode}: {len(rows)} readings, exit {run.returncode}")
    load = driving(ticks)
    print(f"{'peak, MB; cpu, % of one core':44}{'own':>8}{'pss':>8}{'rss':>8}{'cpu':>8}")
    for k in sorted({k for r in rows for k in r}):
        print(f"  {k:42}" + "".join(f"{max(r[k][i] for r in rows if k in r):8.1f}" for i in range(3)) + f"{load.get(k, 0):8.1f}")
    for g in ("navigation", "localisation", ""):
        t = [[sum(v[i] for k, v in r.items() if k.startswith(g)) for i in range(3)] for r in rows if r]
        if t:
            all_cpu = sum(v for k, v in load.items() if k.startswith(g))
            print(f"  {'ALL ' + (g or 'together'):42}" + "".join(f"{max(x[i] for x in t):8.1f}" for i in range(3)) + f"{all_cpu:8.1f}")


if __name__ == "__main__":
    main()
