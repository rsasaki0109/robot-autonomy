#!/usr/bin/env python3
"""Nav2's own bringup parameters (nav2_bringup/params/nav2_params.yaml) for
the THÖR crossings: the robot's radius (0.25 m) and top speed (1 m/s), a
local costmap large enough for 1 m/s (6 x 6 m, laser to 5 m), and the
controller: MPPI (Jazzy's default) or DWB (Nav2's own DWB example).

    python3 scripts/nav2_thor_params.py mppi out.yaml

Tuning, all optional: --inflation M and --scaling F (both costmaps'
inflation radius and cost scaling factor), --obstacle-weight W (DWB's
BaseObstacle.scale or MPPI's CostCritic cost_weight), --speed V (top
speed, m/s), --local-hz HZ (local costmap update rate), --radius M (the
robot's), --no-laser (only the map in both
costmaps, and no collision monitor).
"""

import argparse
import sys

import yaml

SRC = "/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml"
DWB_SRC = "/opt/ros/jazzy/share/nav2_bringup/params/nav2_multirobot_params_all.yaml"

ap = argparse.ArgumentParser()
ap.add_argument("controller", choices=["mppi", "dwb"])
ap.add_argument("out")
ap.add_argument("--inflation", type=float)
ap.add_argument("--scaling", type=float)
ap.add_argument("--obstacle-weight", type=float)
ap.add_argument("--speed", type=float, default=1.0)
ap.add_argument("--local-hz", type=float)
ap.add_argument("--radius", type=float, default=0.25)
ap.add_argument("--no-laser", action="store_true", help="costmaps of the map alone")
a = ap.parse_args()
controller = a.controller
p = yaml.safe_load(open(SRC))
for cm in ("local_costmap", "global_costmap"):
    c = p[cm][cm]["ros__parameters"]
    c["robot_radius"] = a.radius
    c["use_sim_time"] = True
    for layer in ("obstacle_layer", "voxel_layer"):
        if layer in c and "scan" in c[layer]:
            c[layer]["scan"]["obstacle_max_range"] = 5.0
            c[layer]["scan"]["raytrace_max_range"] = 6.0
    if a.no_laser:  # the local costmap then needs the map as well
        c["plugins"] = ["static_layer", "inflation_layer"]
    if a.inflation is not None:
        c["inflation_layer"]["inflation_radius"] = a.inflation
    if a.scaling is not None:
        c["inflation_layer"]["cost_scaling_factor"] = a.scaling
lc = p["local_costmap"]["local_costmap"]["ros__parameters"]
lc["width"] = 6
lc["height"] = 6
if a.local_hz is not None:
    lc["update_frequency"] = a.local_hz
cs = p["controller_server"]["ros__parameters"]
if controller == "mppi":
    cs["FollowPath"]["vx_max"] = a.speed
    if a.obstacle_weight is not None:
        cs["FollowPath"]["CostCritic"]["cost_weight"] = a.obstacle_weight
elif controller == "dwb":
    # DWB as Nav2's own DWB example configures it, at 1 m/s.
    dwb = yaml.safe_load(open(DWB_SRC))["controller_server"]["ros__parameters"]["FollowPath"]
    dwb.update(
        {"max_vel_x": a.speed, "max_speed_xy": a.speed, "acc_lim_x": 2.5, "decel_lim_x": -2.5}
    )
    if a.obstacle_weight is not None:
        dwb["BaseObstacle.scale"] = a.obstacle_weight
    cs["FollowPath"] = dwb
else:
    sys.exit(f"unknown controller {controller}")
vs = p["velocity_smoother"]["ros__parameters"]
vs["max_velocity"] = [a.speed, 0.0, 2.0]
vs["min_velocity"] = [-0.5, 0.0, -2.0]
if a.no_laser:
    p["collision_monitor"]["ros__parameters"]["FootprintApproach"]["enabled"] = False
for node in p.values():
    if isinstance(node, dict) and "ros__parameters" in node:
        node["ros__parameters"]["use_sim_time"] = True
yaml.safe_dump(p, open(a.out, "w"), sort_keys=False)
print("wrote", a.out)
