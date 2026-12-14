# RoboSync

[中文说明](README.zh-CN.md) · [RoboSHM example](examples/roundtrip.py) · [Tests](tests/test_session.py)

Record timestamped NumPy arrays once, then try different alignment tolerances
without rewriting the raw data. For each camera frame, see which joint and
tactile samples were used, how far away they were, and whether they fell
outside your timing budget.

The core needs Python 3.10+ and NumPy. It works with arrays from your own
capture code. All examples run without robot hardware, ROS or a GPU.

## Try it

```bash
git clone https://github.com/itao031016/RoboSync.git
cd RoboSync
python3 -m venv .venv
source .venv/bin/activate
python -m pip install .
robosync-sensors demo recordings/demo
robosync-sensors inspect recordings/demo --reference camera --limit-ms 25
```

The demo writes five synthetic RGB-D frames, ten joint samples and two touch
samples. At a 25 ms tolerance, three of the five camera frames lack a close
enough touch reading.

| Stream | Raw samples | Stale matches | Largest absolute skew |
| --- | ---: | ---: | ---: |
| camera | 5 | 0 | 0 ms |
| joints | 10 | 0 | 10 ms |
| touch | 2 | 3 | 70 ms |

For example, the camera frame at 90 ms is closest to the touch sample at
160 ms. The result includes that sample with `skew_ns=70000000` and
`stale=True`. Rerun **inspect** with another threshold to compare results.
**demo** refuses to overwrite an existing directory.

## Record your own arrays

```python
import numpy as np
from robosync import Recorder, Session

with Recorder("recordings/example") as rec:
    rec.write("arm", 0, {"q": np.array([0.1, 0.2])})
    rec.write("camera", 10_000_000, {"depth_mm": np.ones((48, 64), np.uint16)})
    rec.write("arm", 20_000_000, {"q": np.array([0.3, 0.4])})

session = Session("recordings/example")
limits = {"camera": 0, "arm": 10}  # milliseconds
for frame in session.frames("camera", limits, linear=("arm",)):
    arm = frame.matches["arm"]
    print(arm.stamps_ns, arm.arrays["q"], arm.stale)
    # (0, 20000000) [0.2 0.3] False
```

- Pass nonnegative integer nanoseconds from **one clock domain**. Timestamps
  must strictly increase within each stream. Different streams may arrive
  in any order. Use a single writer and close it before reading.
- Each reference sample produces one frame. The nearest sample wins, with
  ties going to the earlier reading. Skew is the nearest source time minus
  reference time. Positive skew means the source is later. Samples exactly
  on the limit are accepted. Stale samples remain visible for inspection.
- Specify a limit for every recorded stream. Compare `session.streams` with
  your expected streams to detect a sensor that never reported.
- Enable linear interpolation only for continuous floating-point signals with
  matching shapes and keys. Both endpoints must be within tolerance. Otherwise
  the nearest sample is used. Interpolated arrays are float64. Both source
  timestamps and metadata are retained. Skew still refers to the nearest input.
- This is offline alignment. Later samples may contribute. It does not
  synchronize clocks, compensate for drift or guarantee real-time delivery.

## Replay through RoboSHM

On Linux, install the optional [RoboSHM](https://github.com/itao031016/RoboSHM)
integration and run the synthetic round trip in a temporary directory.

```bash
python -m pip install 'git+https://github.com/itao031016/RoboSHM.git@eb0a49dd0a1a4261f502add641d57687c7e6339a'
python examples/roundtrip.py
```

`Recorder.write_packet(stream, packet)` expects a source `stamp_ns` in the
packet metadata. `Session.replay(writer, reference, limits_ms, speed=1)`
publishes one packet per reference timestamp. Speed 1 targets original timing,
2 targets twice the rate, and the default 0 skips delays. Size slots for the
combined payload. Read arrays by names such as `camera.depth_mm` and timing
flags from `packet.meta["sources"]`. Readers can miss overwritten packets.

## Storage and tests

A session contains a UTF-8 `index.jsonl` with a schema header and one row per
sample, plus uncompressed `samples/000000000.npz`, `000000001.npz`, etc. Each
row lists array names in positional order. Use standard numeric or boolean
arrays and JSON metadata. Object arrays are rejected. Only open trusted
recordings. Large sessions can consume substantial disk space and inodes.

Run `python -m pip install '.[test]'` then `python -m pytest -q`. To report
a bug, include Python and NumPy versions plus a small synthetic example.

[Apache-2.0](LICENSE)
