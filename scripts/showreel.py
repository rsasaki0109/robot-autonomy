#!/usr/bin/env python3
"""A showreel of what a costmap navigator (Nav2) cannot do, from the GIFs
of robot-stack, robot-mission and robot-navigation: each scene the GIF,
what happens in it (as the GIF's own README says) and what Nav2 lacks for
it; the THÖR numbers as the README has them.

    python3 scripts/showreel.py docs/media/showreel.mp4 [--root ..]

`--root` is the directory with the robot-stack, robot-mission and
robot-navigation checkouts (default: robot-stack's parent). Needs ffmpeg
with libx264 and DejaVu Sans.
"""

import os
import subprocess
import sys
import tempfile

W, H, FPS = 1280, 720, 30
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
BG = "0x101418"

# (gif, speed, loops, title, what happens, what Nav2 lacks)
SCENES = [
    ("robot-stack/docs/media/thor_nav2_real.gif", 1.0, 1,
     "One recorded crowd crossing (THÖR): real Nav2 vs. planning on a forecast",
     "Nav2 DWB: hit at 5.0 s     Nav2 MPPI: hit at 3.0 s     ours: arrives in 4.4 s, no contact",
     "Nav2 plans on where people stand"),
    ("robot-stack/docs/media/thor_sensed.gif", 1.0, 1,
     "On its own knee-height laser: legs seen, tracked, forecast (red)",
     "It waits for the group and arrives in 8.0 s without contact",
     "Nav2's costmap: a person is an obstacle where they are now"),
    ("robot-stack/docs/media/thor_go2_mujoco.gif", 1.0, 1,
     "The same brain walking a Unitree Go2 in MuJoCo, among recorded people",
     "Laser, tracks 3 s ahead, plan: it lets a person pass and reaches the goal in 8.2 s",
     "Nav2 does not plan in time"),
    ("robot-mission/docs/media/door_upstairs.gif", 1.5, 1,
     "\"Go to the bedroom upstairs\"  (scanned house, HM3D)",
     "It waits for a person on the stairs, climbs, and opens the shut door with its arm",
     "Nav2: one flat map, goals as coordinates"),
    ("robot-mission/docs/media/lift.gif", 1.5, 1,
     "Across floors",
     "It calls a lift and rides four floors up",
     "Nav2: one floor"),
    ("robot-navigation/docs/media/splat_stairs.gif", 1.5, 1,
     "On real 3D ground (a scanned house, HM3D)",
     "A Go2 backs down a staircase to make way for a person coming down, then climbs",
     "Nav2: a 2D costmap, stairs are a wall"),
    ("robot-navigation/docs/media/splat_crawl.gif", 1.0, 2,
     "Under, not around (a scanned basement, HM3D)",
     "A Go2 crouches under a table-tennis table while two people play",
     "Nav2: a table is an obstacle"),
    ("robot-navigation/docs/media/splat_room.gif", 1.0, 1,
     "Over, not around (a Gaussian splat of 311 photographs)",
     "A drone crosses a real living room over people's heads",
     "Nav2: ground robots on a plane"),
]


def esc(s):
    """Text for drawtext, through a textfile (no escaping needed there)."""
    f = tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False)
    f.write(s)
    f.close()
    return f.name


def text(path, size, y, color="white", font=FONT, x="(w-text_w)/2"):
    return (f"drawtext=fontfile={font}:textfile={path}:fontsize={size}:fontcolor={color}"
            f":x={x}:y={y}")


def card(out, lines, seconds):
    """A title card: (text, size, colour, bold) lines, centred."""
    total = sum(s * 1.6 for _, s, _, _ in lines)
    y = (H - total) / 2
    draws = []
    for t, s, c, b in lines:
        draws.append(text(esc(t), s, int(y), c, BOLD if b else FONT))
        y += s * 1.6
    fade = f"fade=in:0:{FPS // 3},fade=out:{int(seconds * FPS) - FPS // 3}:{FPS // 3}"
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "lavfi", "-i", f"color=c={BG}:s={W}x{H}:r={FPS}:d={seconds}",
                    "-vf", ",".join(draws + [fade]), "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", out],
                   check=True)


def scene(out, gif, speed, loops, title, what, lacks):
    area_h = H - 190  # the GIF between the title and the caption
    vf = (f"setpts=PTS/{speed},fps={FPS},scale={W - 80}:{area_h}:force_original_aspect_ratio=decrease:flags=lanczos,"
          f"pad={W}:{H}:(ow-iw)/2:95+({area_h}-ih)/2:color={BG},"
          + text(esc(title), 30, 30, "white", BOLD) + ","
          + text(esc(what), 25, H - 80, "0xffd166") + ","
          + text(esc(lacks), 22, H - 40, "0xc0c8d0")
          + f",fade=in:0:{FPS // 4}")
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", gif],
                               capture_output=True, text=True, check=True).stdout) * loops / speed
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-stream_loop", str(loops - 1), "-i", gif, "-vf",
                    vf + f",fade=out:{int(dur * FPS) - FPS // 4}:{FPS // 4}", "-t", f"{dur:.2f}",
                    "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", "-an", out], check=True)


def main(argv):
    out = argv[1]
    root = argv[argv.index("--root") + 1] if "--root" in argv else os.path.join(os.path.dirname(__file__), "..", "..")
    tmp = tempfile.mkdtemp(prefix="showreel_")
    parts = []

    def part(name):
        parts.append(os.path.join(tmp, f"{len(parts):02d}_{name}.mp4"))
        return parts[-1]

    card(part("title"), [
        ("What Nav2 can't do", 64, "white", True),
        ("Nav2 plans on one flat map, around where people stand.", 28, "0x9aa5b1", False),
        ("This plans in space and time, around where they will be,", 28, "0xffd166", False),
        ("across floors, on 3D ground, from words.", 28, "0xffd166", False),
    ], 4.0)
    first, *rest = SCENES
    scene(part("crossing"), os.path.join(root, first[0]), *first[1:])
    card(part("numbers"), [
        ("197 recorded crowd crossings (THÖR)", 40, "white", True),
        ("collisions", 26, "0x9aa5b1", False),
        ("real Nav2, MPPI          91", 34, "0xef476f", False),
        ("real Nav2, DWB           54", 34, "0xef476f", False),
        ("ours, on its own laser    3", 34, "0x06d6a0", True),
    ], 5.0)
    for s in rest:
        scene(part(os.path.basename(s[0]).split(".")[0]), os.path.join(root, s[0]), *s[1:])
    card(part("end"), [
        ("robot-stack", 56, "white", True),
        ("github.com/rsasaki0109/robot-stack", 28, "0xffd166", False),
        ("All in simulation, on recorded people and scanned places:", 22, "0x9aa5b1", False),
        ("nothing here has run on a real robot yet.", 22, "0x9aa5b1", False),
    ], 5.0)
    lst = os.path.join(tmp, "parts.txt")
    with open(lst, "w") as f:
        f.writelines(f"file '{p}'\n" for p in parts)
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c:v", "libx264",
                    "-crf", "23", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], check=True)
    print(out)


if __name__ == "__main__":
    main(sys.argv)
