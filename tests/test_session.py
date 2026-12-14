import json

import numpy as np
import pytest

from robosync import Recorder, Session
from robosync.cli import demo

MS = 1_000_000
LIMITS = {"camera": 0, "joints": 10, "touch": 25}


@pytest.fixture
def recording(tmp_path):
    path = tmp_path / "data"
    demo(path)
    return Session(path)


def test_alignment_and_staleness(recording):
    frames = list(recording.frames("camera", LIMITS, linear=("joints",)))
    assert len(frames) == 5
    first = frames[0].matches
    assert first["camera"].arrays["depth_mm"].dtype == np.uint16
    assert first["camera"].arrays["rgb"].shape == (48, 64, 3)
    joint = first["joints"]
    assert joint.interpolated and joint.stamps_ns == (0, 20 * MS)
    assert not joint.stale and joint.skew_ns == -10 * MS
    np.testing.assert_allclose(joint.arrays["q_rad"], [0.05, -0.05])
    assert [f.matches["touch"].stale for f in frames] == [
        False,
        True,
        True,
        True,
        False,
    ]
    assert frames[2].matches["touch"].skew_ns == 70 * MS
    assert frames[2].matches["touch"].arrays["cells"].size == 17


def test_inspect_does_not_read_arrays(recording, monkeypatch):
    monkeypatch.setattr(np, "load", lambda *args: pytest.fail("read payload"))
    summary = recording.inspect("camera", LIMITS)
    assert summary["touch"] == {"samples": 2, "stale": 3, "max_abs_skew_ms": 70}
    assert summary["joints"]["stale"] == 0


def test_tie_and_skew_boundary(recording):
    first = next(recording.frames("camera", LIMITS))
    assert first.matches["joints"].stamps_ns == (0,)
    limits = {**LIMITS, "joints": 9.999999}
    m = next(recording.frames("camera", limits, linear=("joints",))).matches["joints"]
    assert m.stale and not m.interpolated


def test_no_extrapolation_and_exact_match(tmp_path):
    path = tmp_path / "data"
    with Recorder(path) as rec:
        for t in (0, 1, 2, 6):
            rec.write("a", t, {"x": np.array([1.0])})
        for t in (1, 5):
            rec.write("b", t, {"x": np.array([float(t)])})
    frames = Session(path).frames("a", {"a": 0, "b": 2e-6}, linear=("b",))
    assert [f.matches["b"].stamps_ns for f in frames] == [(1,), (1,), (1,), (5,)]


def test_roundtrip_packet_and_replay(tmp_path):
    from types import SimpleNamespace

    packet = SimpleNamespace(
        meta={"stamp_ns": 100, "label": "测试"},
        frame_id=8,
        arrays={"values": np.arange(8, dtype=np.int32)[::2]},
    )
    path = tmp_path / "data"
    with Recorder(path) as rec:
        rec.write_packet("cam", packet)
    out = []
    writer = SimpleNamespace(write=lambda *args: out.append(args))
    assert Session(path).replay(writer, "cam", {"cam": 0}) == 1
    fid, meta, arrays = out[0]
    assert fid == 1 and meta["stamp_ns"] == 100
    assert meta["sources"]["cam"]["metadata"][0] == {
        "frame_id": 8,
        "source": packet.meta,
    }
    np.testing.assert_array_equal(arrays["cam.values"], packet.arrays["values"])


def test_timed_replay(recording, monkeypatch):
    from types import SimpleNamespace

    from robosync import session

    clock = [0.0]
    monkeypatch.setattr(session.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(
        session.time, "sleep", lambda delay: clock.__setitem__(0, clock[0] + delay)
    )
    writer = SimpleNamespace(write=lambda *args: None)
    recording.replay(writer, "camera", LIMITS, speed=2)
    assert clock[0] == pytest.approx(0.08)


def test_reject_overwrite_and_invalid_input(tmp_path):
    path = tmp_path / "data"
    with Recorder(path) as rec:
        rec.write("a", 3, {"x": 2})
        for bad in (3, 2, -1, 3.5, True):
            with pytest.raises(ValueError):
                rec.write("a", bad, {"x": 1})
        with pytest.raises(TypeError):
            rec.write("a", 4, {"x": np.array([object()])})
        with pytest.raises(ValueError):
            rec.write("../stream", 4, {"x": 1})
        with pytest.raises(ValueError):
            rec.write("a", 4, {"x": 1}, meta={"x": float("nan")})
        rec.write("a", 4, {"x": 1})
    with pytest.raises(RuntimeError):
        rec.write("a", 5, {"x": 1})
    with pytest.raises(FileExistsError):
        Recorder(path)
    assert len(list(Session(path).frames("a", {"a": 0}))) == 2


@pytest.mark.parametrize("bad", [-1, np.nan, np.inf])
def test_bad_limits(recording, bad):
    with pytest.raises(ValueError):
        recording.inspect("camera", {**LIMITS, "touch": bad})


def test_no_integer_interpolation(recording):
    with pytest.raises(ValueError, match="float"):
        next(recording.frames("camera", {**LIMITS, "touch": 200}, linear=("touch",)))


def test_bad_schema_and_missing_payload(tmp_path):
    path = tmp_path / "data"
    demo(path)
    (path / "samples" / "000000000.npz").unlink()
    with pytest.raises(FileNotFoundError):
        Session(path)
    (path / "index.jsonl").write_text(json.dumps({"schema": "unknown"}))
    with pytest.raises(ValueError, match="schema"):
        Session(path)


def test_recapture_aligned_packet(recording, tmp_path):
    from types import SimpleNamespace

    path = tmp_path / "recapture"
    frame = next(recording.frames("camera", LIMITS, linear="joints"))
    with Recorder(path) as rec:

        def send(frame_id, meta, arrays):
            rec.write_packet(
                "combined", SimpleNamespace(frame_id=frame_id, meta=meta, arrays=arrays)
            )

        frame.publish(SimpleNamespace(write=send), 1)
    match = next(Session(path).frames("combined", {"combined": 0})).matches["combined"]
    np.testing.assert_allclose(match.arrays["joints.q_rad"], [0.05, -0.05])
    assert match.metadata[0]["source"]["sources"]["joints"]["interpolated"]
