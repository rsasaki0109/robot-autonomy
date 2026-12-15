#!/usr/bin/env python3
"""A montage of how this differs from Nav2: the same THÖR crossing driven
by real Nav2 and by this planner, Nav2 and the brain among the same
people in Gazebo, in 3D (`tb3_duel3d.py`), a table of the differences, the
capabilities playing side by side in a grid, and the THÖR numbers.

    python3 scripts/nav2_montage.py docs/media/nav2_montage.mp4 [--root ..]

Uses `showreel.py`'s cards; the GIFs are robot-stack's, robot-mission's and
robot-navigation's (their READMEs say what each shows).
"""

import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from showreel import BG, BOLD, FONT, FPS, H, W, card, esc, scene, text  # noqa: E402

# Tiles: (gif, crop (w:h:x:y) or None, speed, label, what Nav2 does instead)
TILES = [
    ("robot-stack/docs/media/thor_sensed.gif", "306:300:650:60", 1.0,
     "Plans where people will be", "Nav2: where they stand"),
    ("robot-stack/docs/media/thor_go2_mujoco.gif", None, 1.0,
     "Plans for its body's response", "Nav2: a footprint and velocity limits"),
    ("robot-mission/docs/media/door_upstairs.gif", None, 1.5,
     "Goals in words, doors opened", "Nav2: goals as coordinates"),
    ("robot-mission/docs/media/lift.gif", None, 1.5,
     "Across floors, by stairs or lift", "Nav2: one map at a time"),
    ("robot-navigation/docs/media/splat_crawl.gif", None, 1.0,
     "In 3D: under a table", "Nav2: a 2D costmap"),
    ("robot-navigation/docs/media/splat_room.gif", None, 1.0,
     "Flies over people", "Nav2: robots on the ground"),
]
ROWS = [
    ("", "Nav2", "robot-stack"),
    ("people", "obstacles where they are now", "forecast: where they will be"),
    ("plan", "x, y on a 2D costmap", "x, y, z and time"),
    ("map", "one floor", "floors, stairs, lifts"),
    ("goal", "a pose", "\"bring me the book from upstairs\""),
    ("THÖR, 197 crossings", "54 / 91 collisions (DWB / MPPI)", "3 collisions, on its own laser"),
    ("Gazebo, 6 x 5 goals", "24 reached, 84 s, 25 s touching", "30 reached, 78 s, 13 s touching"),
]


def table(out, seconds):
    """The differences, row by row."""
    draws = [text(esc("How it differs from Nav2"), 40, 70, "white", BOLD)]
    y = 200
    for k, (what, nav2, ours) in enumerate(ROWS):
        head = k == 0
        c1, c2 = ("0x9aa5b1", "0x9aa5b1") if head else ("0xef8a9a", "0x7ee0c0")
        size = 26 if head else 24
        draws += [
            # On one baseline, whatever the glyphs.
            text(esc(what), size, f"{y}-ascent", "0xc0c8d0", BOLD if head else FONT, x="60"),
            text(esc(nav2), size, f"{y}-ascent", c1, BOLD if head else FONT, x="330"),
            text(esc(ours), size, f"{y}-ascent", c2, BOLD, x="790"),
        ]
        y += 62 if head else 64
    fade = f"fade=in:0:{FPS // 3},fade=out:{int(seconds * FPS) - FPS // 3}:{FPS // 3}"
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "lavfi", "-i", f"color=c={BG}:s={W}x{H}:r={FPS}:d={seconds}",
                    "-vf", ",".join(draws + [fade]), "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", out],
                   check=True)


def grid(out, root, seconds):
    """The tiles 3 x 2, all playing (looped) at once."""
    cols, rows = 3, 2
    top = 70
    tw, th = W // cols, (H - top) // rows
    vh = th - 62  # the clip, above its two labels
    inputs, chains = [], []
    for k, (gif, crop, speed, label, nav2) in enumerate(TILES):
        inputs += ["-stream_loop", "-1", "-i", os.path.join(root, gif)]
        f = (f"[{k}:v]" + (f"crop={crop}," if crop else "") +
             f"setpts=PTS/{speed},fps={FPS},scale={tw - 16}:{vh}:force_original_aspect_ratio=decrease:flags=lanczos,"
             f"pad={tw}:{th}:(ow-iw)/2:4+({vh}-ih)/2:color={BG},"
             + text(esc(label), 21, th - 54, "0xffd166", BOLD) + ","
             + text(esc(nav2), 17, th - 26, "0xc0c8d0") + f",trim=duration={seconds}[t{k}]")
        chains.append(f)
    layout = "|".join(f"{(k % cols) * tw}_{(k // cols) * th}" for k in range(len(TILES)))
    chains.append("".join(f"[t{k}]" for k in range(len(TILES))) +
                  f"xstack=inputs={len(TILES)}:layout={layout}:fill={BG}[g]")
    chains.append(f"[g]pad={W}:{H}:0:{top}:color={BG}," + text(esc("What Nav2 doesn't do, at once"), 34, 20, "white", BOLD) +
                  f",fade=in:0:{FPS // 3},fade=out:{int(seconds * FPS) - FPS // 3}:{FPS // 3}[v]")
    subprocess.run(["ffmpeg", "-y", "-v", "error", *inputs, "-filter_complex", ";".join(chains), "-map", "[v]",
                    "-t", f"{seconds}", "-r", str(FPS), "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", out],
                   check=True)


def main(argv):
    out = argv[1]
    root = argv[argv.index("--root") + 1] if "--root" in argv else os.path.join(os.path.dirname(__file__), "..", "..")
    tmp = tempfile.mkdtemp(prefix="nav2_montage_")
    parts = []

    def part(name):
        parts.append(os.path.join(tmp, f"{len(parts):02d}_{name}.mp4"))
        return parts[-1]

    card(part("title"), [
        ("Not another Nav2", 60, "white", True),
        ("Nav2 avoids where people are.", 30, "0x9aa5b1", False),
        ("This plans around where they will be.", 30, "0xffd166", False),
    ], 3.0)
    scene(part("duel"), os.path.join(root, "robot-stack/docs/media/thor_nav2_real.gif"), 1.0, 1,
          "The same recorded crossing (THÖR), three times",
          "Nav2 DWB: hit at 5.0 s     Nav2 MPPI: hit at 3.0 s     ours: there in 4.4 s, no contact",
          "real Nav2 (ROS 2 Jazzy) against the forecast planner, people as recorded")
    fade = f"fade=in:0:{FPS // 4},fade=out:{18 * FPS - FPS // 4}:{FPS // 4}"
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", os.path.join(root, "robot-stack/docs/media/tb3_duel3d.mp4"),
                    "-vf", fade, "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", part("tb3_duel")], check=True)
    table(part("table"), 8.0)
    grid(part("grid"), root, 14.0)
    card(part("end"), [
        ("robot-autonomy", 56, "white", True),
        ("github.com/rsasaki0109/robot-autonomy", 28, "0xffd166", False),
        ("All in simulation, on recorded people and scanned places:", 22, "0x9aa5b1", False),
        ("nothing here has run on a real robot yet.", 22, "0x9aa5b1", False),
    ], 4.0)
    lst = os.path.join(tmp, "parts.txt")
    with open(lst, "w") as f:
        f.writelines(f"file '{p}'\n" for p in parts)
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c:v", "libx264",
                    "-crf", "23", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], check=True)
    print(out)


if __name__ == "__main__":
    main(sys.argv)
