"""Nav2's TB3 params with a footprint, set up as Nav2's docs advise for a
robot that is not round: the polygon on both costmaps (in place of
robot_radius), MPPI's CostCritic checking it (consider_footprint), and
Smac's Hybrid-A* planner, which checks it at each heading (NavFn plans a
point). The robot turns on the spot, so the search may too (REEDS_SHEPP,
a small turning radius).

    python3.12 scripts/ros2/nav2_footprint_params.py '[[0.4,0.15],...]' OUT.yaml
    python3.12 scripts/ros2/tb3_compare.py nav2 RUN.jsonl params_file:=OUT.yaml
"""

import sys

import yaml

SOURCE = "/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml"


def main():
    footprint, out = sys.argv[1], sys.argv[2]
    p = yaml.safe_load(open(SOURCE))
    for costmap in ("local_costmap", "global_costmap"):
        params = p[costmap][costmap]["ros__parameters"]
        params.pop("robot_radius", None)
        params["footprint"] = footprint
    p["controller_server"]["ros__parameters"]["FollowPath"]["CostCritic"]["consider_footprint"] = True
    p["planner_server"]["ros__parameters"]["GridBased"] = {
        "plugin": "nav2_smac_planner::SmacPlannerHybrid",
        "motion_model_for_search": "REEDS_SHEPP",
        "minimum_turning_radius": 0.1,
        "angle_quantization_bins": 72,
        "allow_unknown": True,
        "tolerance": 0.25,
        "max_planning_time": 2.0,
    }
    yaml.safe_dump(p, open(out, "w"), sort_keys=False)


if __name__ == "__main__":
    main()
