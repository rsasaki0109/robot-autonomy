#!/usr/bin/env python3
"""`nav2_montage.py` cut to 36 s and turned upright (720 x 1280, for phones):
the THÖR crossing with real Nav2 DWB and MPPI above and the forecast
planner below, Nav2 and the brain in Gazebo in 3D, the THÖR numbers, the capabilities 2 x 3, an end card.

    python3 scripts/nav2_short.py docs/media/nav2_short.mp4 [--root ..]
"""

import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav2_montage import TILES  # noqa: E402
from showreel import BG, BOLD, FONT, FPS, esc, text  # noqa: E402

W, H = 720, 1280
ENC = ["-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20"]


def fades(seconds, n=FPS // 4):
    return f"fade=in:0:{n},fade=out:{int(seconds * FPS) - n}:{n}"


def card(out, lines, seconds):
    """(text, size, colour, bold) lines, centred."""
    y = (H - sum(s * 1.7 for _, s, _, _ in lines)) / 2
    draws = []
    for t, s, c, b in lines:
        draws.append(text(esc(t), s, int(y), c, BOLD if b else FONT))
        y += s * 1.7
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "lavfi", "-i", f"color=c={BG}:s={W}x{H}:r={FPS}:d={seconds}",
                    "-vf", ",".join(draws + [fades(seconds)]), *ENC, out], check=True)


def duel(out, gif, speed=1.2):
    """The GIF's three panels (Nav2 DWB, Nav2 MPPI, forecast): the two Nav2
    ones side by side above, the forecast one large below."""
    dur = 12.6 / speed
    panel = lambda k: f"crop=316:350:{320 * k + 2}:5"  # noqa: E731
    fc = (f"[0:v]setpts=PTS/{speed},fps={FPS},split=3[a][b][c];"
          f"[a]{panel(0)},scale=350:-2:flags=lanczos[dwb];"
          f"[b]{panel(1)},scale=350:-2:flags=lanczos[mppi];"
          f"[c]{panel(2)},scale=540:-2:flags=lanczos[ours];"
          f"color=c={BG}:s={W}x{H}:r={FPS}:d={dur}[bg];"
          f"[bg][dwb]overlay=7:150[t1];[t1][mppi]overlay=363:150[t2];[t2][ours]overlay=90:592[t3];"
          f"[t3]" + ",".join([
              text(esc("The same crowd crossing"), 40, 26, "white", BOLD),
              text(esc("recorded people (THÖR), three robots"), 24, 78, "0xc0c8d0"),
              text(esc("real Nav2"), 26, 114, "0xef8a9a", BOLD),
              text(esc("this planner, on a forecast"), 26, 552, "0x7ee0c0", BOLD),
              text(esc("Nav2 hit at 5.0 s and 3.0 s.  This: no contact."), 24, 1218, "0xffd166"),
              fades(dur)]) + "[v]")
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", gif, "-filter_complex", fc, "-map", "[v]",
                    "-t", f"{dur:.2f}", *ENC, out], check=True)


def gazebo(out, video, speed=2.0):
    """`tb3_duel3d.mp4`'s two panels, each with its label and its status
    line, Nav2's above the brain's."""
    dur = 18.0 / speed
    panel = lambda x: f"crop=620:545:{x}:80,scale=640:-2:flags=lanczos"  # noqa: E731
    fc = (f"[0:v]setpts=PTS/{speed},fps={FPS},split=2[a][b];[a]{panel(13)}[n];[b]{panel(646)}[o];"
          f"color=c={BG}:s={W}x{H}:r={FPS}:d={dur}[bg];[bg][n]overlay=40:118[t1];[t1][o]overlay=40:690[t2];"
          f"[t2]" + ",".join([
              text(esc("People who do not give way"), 38, 26, "white", BOLD),
              text(esc("in Gazebo, the same people for both, x12"), 24, 76, "0xc0c8d0"),
              fades(dur)]) + "[v]")
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", video, "-filter_complex", fc, "-map", "[v]",
                    "-t", f"{dur:.2f}", *ENC, out], check=True)


def grid(out, root, seconds):
    cols, rows, top = 2, 3, 110
    tw, th = W // cols, (H - top - 20) // rows
    vh = th - 74
    inputs, chains = [], []
    for k, (gif, crop, speed, label, nav2) in enumerate(TILES):
        inputs += ["-stream_loop", "-1", "-i", os.path.join(root, gif)]
        chains.append(
            f"[{k}:v]" + (f"crop={crop}," if crop else "") +
            f"setpts=PTS/{speed},fps={FPS},scale={tw - 12}:{vh}:force_original_aspect_ratio=decrease:flags=lanczos,"
            f"pad={tw}:{th}:(ow-iw)/2:4+({vh}-ih)/2:color={BG},"
            + text(esc(label), 20, th - 64, "0xffd166", BOLD) + ","
            + text(esc(nav2), 17, th - 34, "0xc0c8d0") + f",trim=duration={seconds}[t{k}]")
    layout = "|".join(f"{(k % cols) * tw}_{(k // cols) * th}" for k in range(len(TILES)))
    chains.append("".join(f"[t{k}]" for k in range(len(TILES))) +
                  f"xstack=inputs={len(TILES)}:layout={layout}:fill={BG}[g]")
    chains.append(f"[g]pad={W}:{H}:0:{top}:color={BG},"
                  + text(esc("What Nav2 doesn't do"), 40, 36, "white", BOLD) + f",{fades(seconds)}[v]")
    subprocess.run(["ffmpeg", "-y", "-v", "error", *inputs, "-filter_complex", ";".join(chains), "-map", "[v]",
                    "-t", f"{seconds}", "-r", str(FPS), *ENC, out], check=True)


def main(argv):
    out = argv[1]
    root = argv[argv.index("--root") + 1] if "--root" in argv else os.path.join(os.path.dirname(__file__), "..", "..")
    tmp = tempfile.mkdtemp(prefix="nav2_short_")
    parts = []

    def part(name):
        parts.append(os.path.join(tmp, f"{len(parts):02d}_{name}.mp4"))
        return parts[-1]

    card(part("title"), [
        ("Not another Nav2", 54, "white", True),
        ("Nav2 avoids where people are.", 28, "0x9aa5b1", False),
        ("This plans for where", 32, "0xffd166", True),
        ("they will be.", 32, "0xffd166", True),
    ], 2.5)
    duel(part("duel"), os.path.join(root, "robot-stack/docs/media/thor_nav2_real.gif"))
    gazebo(part("gazebo"), os.path.join(root, "robot-stack/docs/media/tb3_duel3d.mp4"))
    card(part("numbers"), [
        ("197 recorded", 40, "white", True),
        ("crowd crossings", 40, "white", True),
        ("collisions", 26, "0x9aa5b1", False),
        ("real Nav2 MPPI   91", 36, "0xef476f", False),
        ("real Nav2 DWB    54", 36, "0xef476f", False),
        ("this, own laser   3", 36, "0x06d6a0", True),
    ], 3.5)
    grid(part("grid"), root, 8.0)
    card(part("end"), [
        ("robot-autonomy", 50, "white", True),
        ("github.com/rsasaki0109", 26, "0xffd166", False),
        ("/robot-autonomy", 26, "0xffd166", False),
        ("In simulation, on recorded people", 20, "0x9aa5b1", False),
        ("and scanned places; not yet on a real robot.", 20, "0x9aa5b1", False),
    ], 2.5)
    lst = os.path.join(tmp, "parts.txt")
    with open(lst, "w") as f:
        f.writelines(f"file '{p}'\n" for p in parts)
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c:v", "libx264",
                    "-crf", "23", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out], check=True)
    print(out)


if __name__ == "__main__":
    main(sys.argv)
