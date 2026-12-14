"""Append raw samples, then choose an alignment policy at read time."""

from __future__ import annotations

import json
import math
import re
import time
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path

import numpy as np

SCHEMA = "robosync.sensors.v1"


def _stamp(value):
    if not isinstance(value, (int, np.integer)) or isinstance(value, bool) or value < 0:
        raise ValueError("expected a nonnegative integer timestamp in nanoseconds")
    return int(value)


def _name(value):
    if not isinstance(value, str) or not re.fullmatch(r"[a-zA-Z0-9_-]+", value):
        raise ValueError("use letters, digits, underscores and hyphens for names")
    return value


def _validate(stream, stamp_ns, names, meta, last):
    _name(stream)
    stamp_ns = _stamp(stamp_ns)
    if stamp_ns <= last.get(stream, -1):
        raise ValueError(f"{stream}: timestamps must strictly increase")
    if not names or len(set(names)) != len(names):
        raise ValueError("expected one or more distinct array names")
    for name in names:
        for part in name.split(".") if isinstance(name, str) else [name]:
            _name(part)
    if not isinstance(meta, dict) or not all(isinstance(k, str) for k in meta):
        raise TypeError("expected a metadata dictionary with string keys")
    return stamp_ns


def _path(root, index):
    return root / "samples" / f"{index:09d}.npz"


class Recorder:
    """Single-threaded recorder. Refuses to overwrite any existing directory."""

    def __init__(self, directory: str | Path):
        self.root = Path(directory)
        self.root.mkdir(mode=0o700, parents=True, exist_ok=False)
        (self.root / "samples").mkdir()
        self._file = (self.root / "index.jsonl").open("x", encoding="utf-8")
        self._file.write(json.dumps({"schema": SCHEMA}) + "\n")
        self._file.flush()
        self._last = {}
        self._count = 0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self._file.close()

    def write(self, stream: str, stamp_ns: int, arrays: dict, *, meta=None):
        """Persist one sample without modifying previously recorded timestamps."""
        if self._file.closed:
            raise RuntimeError("recorder is closed")
        meta = {} if meta is None else meta
        names = list(arrays)
        stamp_ns = _validate(stream, stamp_ns, names, meta, self._last)
        values = [np.asarray(arrays[name]) for name in names]
        for value in values:
            dt = value.dtype
            if dt.kind not in "buifc" or dt.itemsize > (16 if dt.kind == "c" else 8):
                raise TypeError("expected standard numeric or boolean arrays")
        row = {"stream": stream, "stamp_ns": stamp_ns, "names": names, "meta": meta}
        line = json.dumps(row, ensure_ascii=False, allow_nan=False)
        # Positional keys keep user-provided names out of the ZIP member paths.
        path = _path(self.root, self._count)
        tmp = path.with_suffix(".tmp")
        with tmp.open("wb") as f:
            np.savez(f, *values)
        tmp.replace(path)
        self._file.write(line + "\n")
        self._file.flush()
        self._last[stream] = stamp_ns
        self._count += 1

    def write_packet(self, stream, packet):
        """Ingest a RoboSHM packet carrying an explicit source stamp_ns."""
        self.write(
            stream,
            packet.meta["stamp_ns"],
            packet.arrays,
            meta={"frame_id": int(packet.frame_id), "source": packet.meta},
        )


@dataclass(frozen=True)
class Match:
    arrays: dict[str, np.ndarray]
    stamps_ns: tuple[int, ...]
    skew_ns: int
    stale: bool
    metadata: tuple[dict, ...]

    @property
    def interpolated(self):
        return len(self.stamps_ns) == 2


@dataclass(frozen=True)
class Frame:
    stamp_ns: int
    matches: dict[str, Match]

    def publish(self, writer, frame_id: int):
        """Emit one aligned frame to a RoboSHM-compatible writer."""
        arrays = {}
        sources = {}
        for stream, match in self.matches.items():
            arrays.update(
                {f"{stream}.{name}": arr for name, arr in match.arrays.items()}
            )
            sources[stream] = {
                "stamps_ns": list(match.stamps_ns),
                "skew_ns": match.skew_ns,
                "stale": match.stale,
                "interpolated": match.interpolated,
                "metadata": list(match.metadata),
            }
        writer.write(frame_id, {"stamp_ns": self.stamp_ns, "sources": sources}, arrays)


class Session:
    """Index timestamps in memory and load arrays only for selected samples."""

    def __init__(self, directory: str | Path):
        self.root = Path(directory)
        self._times = {}
        self._rows = {}
        last = {}
        with (self.root / "index.jsonl").open(encoding="utf-8") as f:
            if json.loads(f.readline()).get("schema") != SCHEMA:
                raise ValueError("unsupported session schema")
            for index, line in enumerate(f):
                row = json.loads(line)
                stream = row["stream"]
                t = _validate(stream, row["stamp_ns"], row["names"], row["meta"], last)
                if not _path(self.root, index).is_file():
                    raise FileNotFoundError(_path(self.root, index))
                self._times.setdefault(stream, []).append(t)
                self._rows.setdefault(stream, []).append((index, row))
                last[stream] = t

    @property
    def streams(self):
        return tuple(self._times)

    def _load(self, stream, pos):
        index, row = self._rows[stream][pos]
        with np.load(_path(self.root, index), allow_pickle=False) as data:
            return {name: data[f"arr_{i}"] for i, name in enumerate(row["names"])}

    def _plan(self, reference, limits_ms, linear):
        if reference not in self._times:
            raise ValueError(f"unknown reference stream: {reference}")
        if isinstance(linear, str):
            linear = (linear,)
        linear = set(linear)
        if set(limits_ms) != set(self.streams) or not linear <= set(self.streams):
            raise ValueError(
                "supply one limit per recorded stream and known linear streams"
            )
        limits = {}
        for key, value in limits_ms.items():
            if not math.isfinite(value) or value < 0:
                raise ValueError("expected finite, nonnegative limits in milliseconds")
            limits[key] = round(value * 1_000_000)
        for target in self._times[reference]:
            selections = {}
            for key, ts in self._times.items():
                pos = bisect_left(ts, target)
                candidates = [j for j in (pos - 1, pos) if 0 <= j < len(ts)]
                nearest = min(candidates, key=lambda j: abs(ts[j] - target))
                skew = ts[nearest] - target
                pair = (
                    key in linear
                    and 0 < pos < len(ts)
                    and skew != 0
                    and max(target - ts[pos - 1], ts[pos] - target) <= limits[key]
                )
                indices = (pos - 1, pos) if pair else (nearest,)
                selections[key] = (indices, skew, abs(skew) > limits[key])
            yield target, selections

    def frames(self, reference, limits_ms, *, linear=()):
        """Choose the nearest sample per stream, optionally interpolating float data."""
        for target, plan in self._plan(reference, limits_ms, linear):
            matches = {}
            for key, (positions, skew, stale) in plan.items():
                stamps = tuple(self._times[key][j] for j in positions)
                metadata = tuple(self._rows[key][j][1]["meta"] for j in positions)
                arrays = self._load(key, positions[0])
                if len(positions) == 2:
                    right = self._load(key, positions[1])
                    alpha = (target - stamps[0]) / (stamps[1] - stamps[0])
                    if arrays.keys() != right.keys():
                        raise ValueError(f"{key}: inconsistent array keys")
                    for name, a in arrays.items():
                        b = right[name]
                        if (
                            a.dtype.kind != "f"
                            or b.dtype.kind != "f"
                            or a.shape != b.shape
                        ):
                            raise ValueError(
                                f"{key}: linear mode needs matching float arrays"
                            )
                        arrays[name] = np.asarray(
                            (1 - alpha) * a.astype(float) + alpha * b.astype(float)
                        )
                matches[key] = Match(arrays, stamps, skew, stale, metadata)
            yield Frame(target, matches)

    def inspect(self, reference, limits_ms):
        """Summarize timing without decoding image or signal payloads."""
        report = {
            k: {"samples": len(ts), "stale": 0, "max_abs_skew_ms": 0.0}
            for k, ts in self._times.items()
        }
        for _, plan in self._plan(reference, limits_ms, ()):
            for k, (_, skew, stale) in plan.items():
                report[k]["stale"] += int(stale)
                report[k]["max_abs_skew_ms"] = max(
                    report[k]["max_abs_skew_ms"], abs(skew) / 1e6
                )
        return report

    def replay(self, writer, reference, limits_ms, *, linear=(), speed=0.0):
        """Publish aligned frames, using original spacing divided by speed, or no delay at zero."""
        if not math.isfinite(speed) or speed < 0:
            raise ValueError("speed must be finite and nonnegative")
        start = None
        count = 0
        for count, frame in enumerate(
            self.frames(reference, limits_ms, linear=linear), 1
        ):
            if start is None:
                start, first = time.monotonic(), frame.stamp_ns
            if speed:
                delay = (frame.stamp_ns - first) / 1e9 / speed - (
                    time.monotonic() - start
                )
                if delay > 0:
                    time.sleep(delay)
            frame.publish(writer, count)
        return count
