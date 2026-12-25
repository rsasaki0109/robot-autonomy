#!/usr/bin/env python3
"""The licences of the crates in the two executables, for the release.

    python3 ros2/release/third_party.py > THIRD_PARTY.txt
"""

import glob
import json
import os
import subprocess

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
BUILT = [["Cargo.toml", "--features", "navigation,perception"], ["ros2/brain_node/Cargo.toml"]]


def crates():
    found = {}
    for manifest, *more in BUILT:
        out = subprocess.run(["cargo", "metadata", "--locked", "--format-version", "1", "--manifest-path", manifest, *more],
                             cwd=ROOT, check=True, capture_output=True, text=True).stdout
        for p in json.loads(out)["packages"]:
            if p["source"]:
                found[p["name"], p["version"]] = p
    return [p for _, p in sorted(found.items())]


def main():
    texts = {}  # a licence's text -> whose it is
    for p in crates():
        name = f"{p['name']} {p['version']}"
        print(f"{name}: {p['license'] or 'see below'}  {p['repository'] or ''}")
        here = os.path.dirname(p["manifest_path"])
        files = [f for w in ("LICEN[SC]E*", "COPYING*", "NOTICE*", "UNLICENSE*") for f in sorted(glob.glob(os.path.join(here, w)))]
        for f in filter(os.path.isfile, files):
            with open(f, encoding="utf-8", errors="replace") as t:
                texts.setdefault(t.read().strip(), []).append(name)
    for text, names in texts.items():
        print("\n" + "=" * 78 + "\n" + ", ".join(names) + "\n" + "-" * 78 + "\n" + text)


if __name__ == "__main__":
    main()
