"""RoboSHM → recording → alignment → separate RoboSHM channel. Synthetic data only."""

import tempfile
from contextlib import closing
from pathlib import Path

import numpy as np
from roboshm import RingReader, RingWriter

from robosync import Recorder, Session


def main():
    with tempfile.TemporaryDirectory(dir="/dev/shm") as directory:
        path = Path(directory) / "session"
        with (
            closing(RingWriter("camera", 65536, directory=directory)) as source,
            closing(RingReader("camera", directory)) as subscriber,
            Recorder(path) as recorder,
        ):
            for i in range(3):
                depth = np.full((48, 64), 1000 + i, dtype=np.uint16)
                source.write(
                    i, {"stamp_ns": (i * 20 + 10) * 1_000_000}, {"depth_mm": depth}
                )
                recorder.write_packet("camera", subscriber.read_latest())
            for i in range(4):
                recorder.write("joints", i * 20_000_000, {"q": np.array([float(i)])})

        session = Session(path)
        limits = {"camera": 0, "joints": 10}
        with (
            closing(RingWriter("aligned", 65536, directory=directory)) as output,
            closing(RingReader("aligned", directory)) as reader,
        ):
            count = session.replay(output, "camera", limits, linear=("joints",))
            assert count == 3
            for fid in range(1, count + 1):
                packet = reader.read_frame(fid)
                depth_mm = packet.arrays["camera.depth_mm"][0, 0]
                q = packet.arrays["joints.q"][0]
                assert depth_mm == 999 + fid and q == fid - 0.5
                print(f"Frame {fid} | depth {depth_mm} mm | joint {q:.1f} rad")


if __name__ == "__main__":
    main()
