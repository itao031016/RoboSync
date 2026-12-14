"""Create a synthetic session or inspect timing in a local recording."""

import argparse
import json

import numpy as np

from .session import Recorder, Session


def demo(directory):
    """Five RGB-D frames, faster joint data and two tactile samples."""
    ms = 1_000_000
    with Recorder(directory) as rec:
        for i in range(5):
            rec.write(
                "camera",
                (10 + 40 * i) * ms,
                {
                    "rgb": np.full((48, 64, 3), i, dtype=np.uint8),
                    "depth_mm": np.full((48, 64), 1000 + i, dtype=np.uint16),
                },
            )
        for i in range(10):
            rec.write(
                "joints", 20 * i * ms, {"q_rad": np.array([i, -i], dtype=float) / 10}
            )
        for i in (0, 160):
            rec.write("touch", i * ms, {"cells": np.full(17, i, dtype=np.uint16)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    generate = commands.add_parser(
        "demo", help="write synthetic samples into a new directory"
    )
    generate.add_argument("directory")
    inspect = commands.add_parser("inspect", help="check nearest-sample timing")
    inspect.add_argument("directory")
    inspect.add_argument("--reference", default="camera")
    inspect.add_argument("--limit-ms", type=float, default=25)
    args = parser.parse_args()
    if args.command == "demo":
        demo(args.directory)
    else:
        session = Session(args.directory)
        limits = dict.fromkeys(session.streams, args.limit_ms)
        print(json.dumps(session.inspect(args.reference, limits), indent=2))
