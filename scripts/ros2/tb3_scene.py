"""Variants of Nav2's TurtleBot3 sandbox, chosen by `TB3_SCENE`.

`TB3_SCENE=corridor` (`tb3_compare.py --corridor` sets it for everything
it starts): two thin walls along the lane at y = 0.55 m from x = -1.3 to
1.3 m make a corridor 1.0 m wide inside (0.8 m at the sandbox's pillars,
which stand in its walls), room for the waffle (0.44 m across) or a
person (0.4 m), not both side by side. Two more walls at x = 0, from the
corridor to the arena's wall north and south, close the ways round, so
the corridor is the only way from the west half to the east. One person
walks through it from its east end and stands 8 s outside each end
(x = +-1.6 m) before turning back (`tb3_people.py`), so it is free for a
while after they come out; the robot drives from one end to the other
and back, twice. The walls are put into Gazebo (`spawn_walls`) and into
the map that both Nav2 and the brain are given (`map_yaml`), so neither
takes them for people. Results: results/tb3_people_compare.txt.
"""

import os
import subprocess
import tempfile

SANDBOX = "/opt/ros/jazzy/share/nav2_bringup/maps/tb3_sandbox.yaml"
# (x0, y0, x1, y1) in the map frame (m).
CORRIDOR_WALLS = [(-1.3, -0.05, 1.3, 0.05), (-1.3, 1.05, 1.3, 1.15), (-0.05, 1.15, 0.05, 2.7), (-0.05, -2.7, 0.05, -0.05)]
CORRIDOR_LANE = ((1.6, 0.55), (-1.6, 0.55))
CORRIDOR_PAUSE_S = 8.0
CORRIDOR_GOALS = [(-2.05, 0.55, 0.0), (2.05, 0.55, 3.14), (-2.05, 0.55, 0.0), (2.05, 0.55, 3.14), (-2.05, 0.55, 0.0)]
WALL_SDF = """<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>
<link name="l"><pose>0 0 0.3 0 0 0</pose>
<collision name="c"><geometry><box><size>{sx} {sy} 0.6</size></box></geometry></collision>
<visual name="v"><geometry><box><size>{sx} {sy} 0.6</size></box></geometry></visual>
</link></model></sdf>"""


def name():
    return os.environ.get("TB3_SCENE", "")


def boxes():
    return CORRIDOR_WALLS if name() == "corridor" else []


def map_yaml():
    """The map to give Nav2 and the brain: the sandbox's, with this scene's
    walls drawn in (a file in the temp directory, made once); with
    `TB3_MAP_M`, in the middle of open floor that many metres square."""
    side = float(os.environ.get("TB3_MAP_M", 0))
    return in_a_hall(scene_yaml(), side) if side else scene_yaml()


def in_a_hall(path, side):
    """`path`'s map with free floor round it, `side` m square: the same
    drive on a large site's map, for what the map's size costs."""
    import yaml
    from PIL import Image

    out = os.path.join(tempfile.gettempdir(), f"{os.path.basename(path)[:-5]}_{side:g}m")
    meta = yaml.safe_load(open(path))
    im = Image.open(os.path.join(os.path.dirname(path), meta["image"])).convert("L")
    res = meta["resolution"]
    n = round(side / res)
    left, below = (n - im.size[0]) // 2, (n - im.size[1]) // 2
    big = Image.new("L", (n, n), 254)
    big.paste(im, (left, n - im.size[1] - below))
    big.save(out + ".pgm")
    meta["image"] = out + ".pgm"
    meta["origin"] = [meta["origin"][0] - left * res, meta["origin"][1] - below * res, 0.0]
    with open(out + ".yaml", "w") as f:
        yaml.safe_dump(meta, f)
    return out + ".yaml"


def scene_yaml():
    if not boxes():
        return SANDBOX
    # Named by the walls, so that a change to them makes a new file.
    out = os.path.join(tempfile.gettempdir(), f"tb3_{name()}_{abs(hash(tuple(boxes()))) % 10**8}.yaml")
    if os.path.exists(out):
        return out
    import yaml
    from PIL import Image

    meta = yaml.safe_load(open(SANDBOX))
    im = Image.open(os.path.join(os.path.dirname(SANDBOX), meta["image"])).copy()
    px = im.load()
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    h = im.size[1]
    for x0, y0, x1, y1 in boxes():
        for i in range(round((x0 - ox) / res), round((x1 - ox) / res)):
            for j in range(round((y0 - oy) / res), round((y1 - oy) / res)):
                px[i, h - 1 - j] = 0
    pgm = out[:-5] + ".pgm"
    im.save(pgm)
    meta["image"] = pgm
    with open(out, "w") as f:
        yaml.safe_dump(meta, f)
    return out


def spawn_walls(world="default"):
    """Put this scene's walls into a running Gazebo."""
    for k, (x0, y0, x1, y1) in enumerate(boxes()):
        subprocess.run(
            ["/opt/ros/jazzy/lib/ros_gz_sim/create", "-world", world, "-name", f"wall{k}",
             "-string", WALL_SDF.format(name=f"wall{k}", sx=x1 - x0, sy=y1 - y0),
             "-x", str((x0 + x1) / 2), "-y", str((y0 + y1) / 2), "-z", "0.0"],
            check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
